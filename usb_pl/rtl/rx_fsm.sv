// USB 2.0 Device RX protocol FSM.
// This block validates received packets and reports a received Host ACK.
// It does NOT itself drive an ACK/NAK/STALL onto D+/D-; the endpoint/TX
// controller must choose the response after endpoint acceptance is known.
//
// PHY timing update: after EOP, rx_active remains asserted for one final
// status/error-reporting cycle. The FSM therefore waits in S_EOP_WAIT until
// rx_active deasserts before evaluating or delivering the packet. A one-byte
// handshake with SOP and EOP in the same cycle follows the same wait path.
//
// CHANGE: every packet now goes S_DONE -> S_ERROR -> S_IDLE (S_ERROR is no longer
// reached only on a bad verdict). tx_err = (state == S_ERROR), a one-cycle pulse
// one clock after S_DONE. rx_err_flags is valid in S_DONE and the same in S_ERROR.
/*module usb2_rx_fsm_err #(
    // Timer clock is 60 MHz. USB2 bit-times per timer clock:
    //   LS: 40 clocks/bit, FS: 5 clocks/bit, HS: 8 bits/clock.
    // LS/FS use 17 bit times (inside the required [16,18) timeout window).
    // HS uses 816 bit times (the latest permitted timeout boundary).
    // HSX is an eUSB2V2 extension, not part of the USB 2.0 timing requirements.
    parameter int LIM_LS  = 17 * 40,  // 680 clocks = 17 low-speed bit times
    parameter int LIM_FS  = 17 * 5,   // 85 clocks  = 17 full-speed bit times
    parameter int LIM_HS  = 816 / 8,  // 102 clocks = 816 high-speed bit times
    parameter int LIM_HSX = 60        // eUSB2V2 extension: 1 us at 60 MHz
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic [6:0]  set_address,      // current USB device address
    input  logic        set_addr_valid,   // set_address is programmed and valid
    input  logic [15:0] endpoint_enable,  // bit n = 1: endpoint n is enabled
    input  logic        ep_space_available, // 1: RX space available for this data packet
    input  logic [1:0]  ep_type,          // type of the current OUT endpoint: 00 ctrl, 01 iso, 10 bulk, 11 intr
    // Host-response event from the TX side (one-cycle pulse).
    // A good Host ACK is accepted whenever it arrives; no response-timeout
    // output is provided by this FSM.
    input  logic        rsp_expected,

    // ---- PHY
    input  logic        sop,
    input  logic        eop,
    input  logic        rx_active,
    input  logic [7:0]  rx_byte,
    input  logic        rx_byte_valid,
    input  logic        stuff_err,
    input  logic        sync_err,
    input  logic        align_err,
    input  logic        line_err,        // PHY line error (reported as rx_err_flags[8])


    // ---- status from usb2_rx_buffer
    input  logic        ring_full,       // payload ring has no room for another byte
    input  logic        desc_full,       // descriptor FIFO has no room

    // ---- to usb2_rx_buffer: payload handling
    output logic [7:0]  in_byte,             // PHY byte (not registered; the buffer delay line must register it)
    output logic        payload_byte_take,   // a byte enters the 2-byte delay line
    output logic        payload_push,        // oldest delay-line byte is payload
    output logic [10:0] payload_cnt,         // payload bytes of this packet (CRC16 not counted)
    output logic        pkt_err_any,         // packet already unusable: gate the ring write
    output logic        ctx_is_setup,        // current data packet belongs to a SETUP token
    output logic        pkt_drop,            // abort / error / ignore: roll the ring back
    output logic        data_commit,         // good non-SETUP data packet: keep its payload
    output logic        setup_start,         // good SETUP data packet: stream 8 setup bytes

    // ---- to usb2_rx_buffer: descriptor
    output logic        verdict_done,        // FSM is in DONE
    output logic        pkt_deliver,         // queue a descriptor: good token / data / ACK
    output logic [3:0]  info_pid,
    output logic [3:0]  info_ep,
    output logic        info_is_data,
    output logic        info_is_setup,
    output logic [10:0] info_len,

    // ---- to TX side
    output logic        bt_pid_valid,        // 1 clk, one cycle after rx_byte (PID byte): PID check good
    output logic        tx_pid_valid,
 //   output logic        tx_pkt_good,         // S_DONE and a good token / data packet: use this to build a handshake
    output logic        tx_ack,              // valid (error-free) ACK received from the HOST
    output logic        tx_err,              // 1 clk, high in S_ERROR (one clock after every S_DONE)

    // ---- error reporting
    output logic [11:0] rx_err_flags,        // [11] endpoint disabled, [10] address mismatch, [9] timeout, [8:0] packet errors

    // ---- SOF
    output logic        rx_sof_valid
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    // One state per packet-type phase (PID[1:0] group decides the format):
    //   token / SOF (01): S_TOK_B1 -> S_TOK_B2 -> S_TOK_END   (3 bytes, CRC5)
    //   data        (11): S_DATA                              (PID + payload + CRC16)
    //   handshake   (10): S_HSHK                              (PID only; extra byte = len error)
    // The exact PID (OUT/IN/SETUP/PING/SOF, DATA0/1/2/M, ACK) is kept in pkt_pid.
    localparam logic [3:0] S_IDLE    = 4'd0,
                           S_TOK_B1  = 4'd1,   // token PID seen, waiting for byte 1 (addr/ep[0] or frame[7:0])
                           S_TOK_B2  = 4'd2,   // waiting for byte 2 (ep[3:1]+crc5 or frame[10:8]+crc5)
                           S_TOK_END = 4'd3,   // both token bytes seen: only eop is legal
                           S_DATA    = 4'd4,   // data packet body
                           S_HSHK    = 4'd5,   // handshake (ACK): only eop is legal
                           S_IGN     = 4'd6,
                           S_PID_ERR = 4'd7,
                           S_DONE    = 4'd8,
                           S_ERROR   = 4'd9,
                           S_EOP_WAIT = 4'd10;

    localparam logic [3:0] PID_OUT   = 4'b0001,
                           PID_IN    = 4'b1001,
                           PID_SETUP = 4'b1101,
                           PID_PING  = 4'b0100,
                           PID_SOF   = 4'b0101,
                           PID_DATA0 = 4'b0011,
                           PID_DATA1 = 4'b1011,
                           PID_DATA2 = 4'b0111,
                           PID_MDATA = 4'b1111,
                           PID_ACK   = 4'b0010;

    //--------------------------------------------------------------------------
    // Declarations
    //--------------------------------------------------------------------------

    // PHY inputs ("in_*", direct, not registered)
    logic        in_sop, in_eop, in_active, in_active_d, in_valid;
    logic        in_stuff_err, in_sync_err, in_align_err, in_line_err, in_rx_err;
    logic        eop_seen;
    logic        pkt_abort;

    // FSM
    logic [3:0]  state, state_next, ended_in_state;
    logic        in_body_state, decode_cycle;
    logic [3:0]  decoded_state;
    logic [1:0]  pid_grp;                // PID[1:0]: 01 token, 11 data, 10 handshake, 00 special
    logic [3:0]  state_after_byte;       // state this body byte moves the FSM to (eop on last byte)
    logic        rx_crc16_err;
    // per-packet registers
    logic [3:0]  pkt_pid;
    logic [10:0] pkt_byte_cnt;           // counts the PID too, saturates at 2047
    logic [4:0]  crc5, crc5_next;
    logic [15:0] crc16, crc16_next;
    logic [15:0] byte_sr;                // newest two bytes, current one included (same cycle as rx_byte): [15:8] previous, [7:0] current
    logic [15:0] byte_hist;              // registered history: the two bytes before the current one, [15:8] older, [7:0] newer
    logic [15:0] crc_pair;               // the two CRC16 bytes as they arrive: {second, first}
    logic [15:0] crc16_final;            // CRC16 engine after the payload AND the 16 CRC16 bits
    logic        crc16_chk_bad;          // comb: received CRC16 != computed, valid on the last byte
    logic        crc16_bad;              // latched at eop, used by the verdict in DONE
    logic [7:0]  tok_byte1;              // token byte 1: {ENDP[0], ADDR[6:0]} / frame[7:0]
    logic [2:0]  tok_byte2_low;          // token byte 2 [2:0]: ENDP[3:1] / frame[10:8]

    // error latches
    logic        lat_pid_err, lat_stuff_err, lat_sync_err, lat_align_err;
    logic        lat_len_err, lat_stuff_in_pid, lat_ovf_err, lat_line_err;
    logic        lat_abort;               // rx_active fell without eop: packet aborted
logic        tx_pkt_good;
    // token context
    logic        ctx_valid;
    logic [3:0]  ctx_ep;
    logic        ctx_set_now, ctx_set_setup;
    logic        ctx_valid_eff, ctx_setup_eff;

    // DATA-after-token turnaround timer.
    // Host response context is handled by a dedicated, explicit FSM below.
    logic        data_wait;

    // Host ACK / response-timeout tracking (see end of file).
    // rsp_timeout remains an internal status; it is not an FSM output port.
    logic       ack_rcvd;
    logic       rsp_timeout;
    logic       host_ack_accept;
    logic       ack_eop_complete;
    logic       ack_early_error;
    logic       ack_early_accept;
    logic       ack_early_seen;
    logic [10:0] data_cnt;
    logic [10:0] turnaround_limit;
    logic        data_timeout, rx_data_tmo;
    logic        timeout_err;                  // DATA-after-token timeout only

    // verdict
    logic        ended_tok_end, ended_sof, ended_token, ended_data, ended_ack, ended_ignored, ended_short;
    logic        ign_stuff_in_pid;
    logic        flag_sync, flag_pid, flag_crc5, flag_crc16, flag_stuff, flag_len, flag_align, flag_line, flag_ign;
    logic        flag_false_eop;
    logic        flag_ovf;
    logic        data_too_short, setup_len_bad, data_too_long;
    logic [10:0] payload_len_max;
    logic [8:0]  err_flags_comb;         // combinational packet flags (bits 0..8), part of rx_err_flags
    logic        verdict_err, verdict_ign, verdict_good, verdict_sof_valid, verdict_pkt_valid;
    logic        pkt_err_hard, pkt_err_soft;
    logic        token_ctx_set, mdata_ctx_set;
    logic        flag_addr_mismatch;
    logic        flag_ep_err;            // token / data aimed at a disabled endpoint
    logic        space_drop;             // good OUT data, but the endpoint has no space
    logic        iso_rx;                 // data packet being received is for an isochronous endpoint
    logic        iso_bad_deliver;        // damaged isochronous data that is still delivered
    logic        dup_drop;               // good OUT data with the wrong toggle: already received
    logic [15:0] exp_toggle, exp_toggle_next;  // per OUT endpoint: 0 expect DATA0, 1 expect DATA1

    // misc
    logic        speed_is_ls, speed_is_hs, speed_is_hsx;
    logic        body_byte_valid, is_data_state;
    logic        pid_check_ok;
    logic        phy_flag_en, in_ign_now, stuff_err_in_pid_byte;

    assign speed_is_ls  = (speed == 2'b00);
    assign speed_is_hs  = speed[1];
    assign speed_is_hsx = (speed == 2'b11);

    //--------------------------------------------------------------------------
    // Byte intake and framing: PHY inputs are used directly (no input register).
    // Only in_active_d and eop_seen are registers: they need the previous cycle.
    //--------------------------------------------------------------------------
    assign in_sop       = sop;
    assign in_eop       = eop;
    assign in_active    = rx_active;
    assign in_valid     = rx_byte_valid & rx_active;
    assign in_byte      = rx_byte;
    assign in_stuff_err = stuff_err;
    assign in_sync_err  = sync_err;
    assign in_align_err = align_err;
    assign in_line_err  = line_err;
    assign in_rx_err    = stuff_err | sync_err | align_err;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_active_d <= 1'b0;
            eop_seen    <= 1'b0;
        end else begin
            in_active_d <= in_active;
            // FIX: a one-byte packet has sop and eop in the same cycle; that eop counts
            if (in_sop)      eop_seen <= in_eop;
            else if (in_eop) eop_seen <= 1'b1;
        end
    end

    // rx_active fell and no eop came (in that cycle or before): aborted packet
    assign pkt_abort = in_active_d & ~in_active & ~in_eop & ~eop_seen & in_body_state;

    //--------------------------------------------------------------------------
    // PID check (8.3.1): upper nibble = complement of lower nibble; the undefined
    // value 0000 (byte F0h passes the check bits) is also an error.
    //--------------------------------------------------------------------------
    assign pid_check_ok = (in_byte[7:4] == ~in_byte[3:0]) && (in_byte[3:0] != 4'b0000);

    // decode_cycle is now the cycle of rx_byte itself (no input register), so the
    // PID check result is registered here: bt_pid_valid pulses one clock after rx_byte.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) bt_pid_valid <= 1'b0;
        else        bt_pid_valid <= decode_cycle & pid_check_ok;
    end

    //--------------------------------------------------------------------------
    // Receive FSM
    //--------------------------------------------------------------------------
    assign in_body_state = (state != S_IDLE) && (state != S_DONE) && (state != S_ERROR);

    // A sop in IDLE, DONE or ERROR is decoded in that cycle (section 5.8.5).
    // S_EOP_WAIT is deliberately excluded: no new packet is accepted until the
    // PHY drops rx_active after its final status/error-reporting cycle.
    assign decode_cycle = in_sop & in_valid & ~in_body_state;

    // context as seen by the decode cycle: a token accepted in this very DONE cycle counts
    assign ctx_valid_eff = ctx_valid | ctx_set_now;
    assign ctx_setup_eff = ctx_set_now ? ctx_set_setup   : ctx_is_setup;

    // PID decode, section 5.8.2. The PID group (PID[1:0]) decides the packet format:
    // 01 token (3 bytes), 10 handshake (1 byte), 11 data (variable), 00 special.
    assign pid_grp = in_byte[1:0];
    always_comb begin
        decoded_state = S_IGN;
        if (!pid_check_ok) begin
            decoded_state = S_PID_ERR;
        end else begin
            case (pid_grp)
                2'b01: begin                                   // TOKEN group (+ SOF)
                    case (in_byte[3:0])
                        PID_OUT, PID_IN, PID_SETUP: decoded_state = S_TOK_B1;
                        PID_SOF:                    decoded_state = speed_is_ls ? S_IGN : S_TOK_B1;
                        default:                    decoded_state = S_IGN;
                    endcase
                end
                2'b11: begin                                   // DATA group
                    case (in_byte[3:0])
                        PID_DATA0: decoded_state = ctx_valid_eff                                  ? S_DATA : S_IGN;
                        PID_DATA1: decoded_state = (ctx_valid_eff & ~ctx_setup_eff)               ? S_DATA : S_IGN;
                        PID_DATA2: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA : S_IGN;
                        PID_MDATA: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA : S_IGN;
                        default:   decoded_state = S_IGN;
                    endcase
                end
                2'b10: begin                                   // HANDSHAKE group
                    // A device only ever receives ACK from the host; it is accepted
                    // whenever it arrives. NAK / STALL / NYET are device-to-host: ignored.
                    decoded_state = (in_byte[3:0] == PID_ACK) ? S_HSHK : S_IGN;
                end
                default: begin                                 // SPECIAL group: PING (HS only), PRE/ERR, SPLIT
                    decoded_state = (in_byte[3:0] == PID_PING && speed_is_hs) ? S_TOK_B1 : S_IGN;
                end
            endcase
        end
    end

    // State the FSM reaches once the byte being received in this cycle is consumed.
    // Used when eop arrives together with the last byte of the packet.
    always_comb begin
        case (state)
            S_TOK_B1: state_after_byte = S_TOK_B2;
            S_TOK_B2: state_after_byte = S_TOK_END;
            default:  state_after_byte = state;
        endcase
    end

    // next state
    // A one-byte packet (e.g. Host ACK) can have SOP and EOP with the PID.
    // It also waits in S_EOP_WAIT for the PHY's final status cycle.
    always_comb begin
        state_next = state;
        case (state)
            S_IDLE: begin
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            S_DONE: begin
                // CHANGE: always go to S_ERROR after S_DONE (was: verdict_err ? S_ERROR : S_IDLE).
                // A sop decoded in this very cycle still takes priority, so back-to-back
                // packets are not lost (tx_err does not pulse for the finished packet then).
                state_next = S_ERROR;
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            S_ERROR: begin
                state_next = S_IDLE;
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            // EOP has been observed. Keep the packet context alive until the
            // PHY completes its final rx_active status cycle. Error indications
            // in that cycle are latched before the packet verdict is evaluated.
            S_EOP_WAIT: begin
                if (!in_active)
                    state_next = S_DONE;
            end
            default: begin                      // every body state
                if (pkt_abort)      state_next = S_DONE;   // abort also goes DONE -> ERROR -> IDLE
                else if (in_eop)    state_next = S_EOP_WAIT;
                else if (in_valid) begin
                    state_next = state_after_byte;
                end
            end
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            ended_in_state <= S_IDLE;
        end else begin
            state <= state_next;
            // Capture the packet's ending state only on the first EOP cycle.
            // While waiting for rx_active to fall, EOP may remain asserted;
            // do not overwrite the saved packet state with S_EOP_WAIT.
            if (in_body_state && (state != S_EOP_WAIT) && in_eop && !pkt_abort) begin
                ended_in_state <= in_valid ? state_after_byte : state;
            end
            // FIX: one-byte packet (sop and eop in the same cycle): it ended in the
            // state its PID decodes to (S_HSHK for a Host ACK)
            else if (decode_cycle && in_eop) begin
                ended_in_state <= decoded_state;
            end
            // aborted packet (no eop): keep the state it died in so the DONE verdict
            // does not use the previous packet's end state
            else if (pkt_abort) begin
                ended_in_state <= state;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-packet datapath
    //   - pkt_byte_cnt counts the PID too and saturates at 2047
    //   - CRC engines are seeded at the decode cycle; the PID is never included
    //   - token fields are held in shadow registers and used only after the CRC5 check
    //--------------------------------------------------------------------------
    assign body_byte_valid = in_valid & in_body_state & (state != S_EOP_WAIT);
    assign is_data_state   = (state == S_DATA);

    // CRC5: x^5 + x^2 + 1, bits fed LSB first. CRC16: x^16 + x^15 + x^2 + 1.
    always_comb begin
        crc5_next  = crc5;
        crc16_next = crc16;
        for (int i = 0; i < 8; i++) begin
            crc5_next  = {crc5_next[3:0], 1'b0}   ^ ((crc5_next[4]   ^ in_byte[i]) ? 5'b00101   : 5'b00000);
            crc16_next = {crc16_next[14:0], 1'b0} ^ ((crc16_next[15] ^ byte_hist[8+i]) ? 16'h8005   : 16'h0000);
        end
    end

    // Byte history. Every body byte shifts in; the PID byte is never stored.
    // When a byte arrives, byte_hist[15:8] is the oldest of the two held bytes
    // (the one leaving as payload), byte_hist[7:0] the previous byte.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)               byte_hist <= 16'd0;
        else if (body_byte_valid) byte_hist <= {byte_hist[7:0], in_byte};
    end

    // byte_sr: the 16-bit pair is valid in the same cycle as rx_byte, current byte included
    assign byte_sr = {byte_hist[7:0], in_byte};

    // CRC16 engine = payload only: a byte enters it when it leaves the 2-byte history
    // (payload_push). The final two bytes in the history are the received CRC16.
    // EOP may be coincident with the final byte OR may arrive in the following cycle.
    // Select the CRC pair and CRC accumulator accordingly so both PHY timings work.
    // byte_hist[15:8] is the older byte and byte_hist[7:0] is the newer byte.
    always_comb begin
        if (body_byte_valid) begin
            // Current byte is the second CRC byte; byte_hist[7:0] is the first.
            crc_pair = {in_byte, byte_hist[7:0]};
            crc16_final = payload_push ? crc16_next : crc16;
        end else begin
            // EOP is in a separate cycle; both CRC bytes are already in byte_hist.
            crc_pair = {byte_hist[7:0], byte_hist[15:8]};
            crc16_final = crc16;
        end
        for (int i = 0; i < 16; i++) begin
            crc16_final = {crc16_final[14:0], 1'b0} ^
                          ((crc16_final[15] ^ crc_pair[i]) ? 16'h8005 : 16'h0000);
        end
    end
    // pkt_byte_cnt includes PID. If EOP is separate, it already includes all body
    // bytes; if EOP coincides with the final byte, that byte is not counted yet.
    assign crc16_chk_bad = (crc16_final != 16'h800D) |
                           (body_byte_valid ? (pkt_byte_cnt < 11'd2) : (pkt_byte_cnt < 11'd3));

    // Check CRC at EOP even when rx_byte_valid is low in the EOP cycle.
    assign rx_crc16_err = in_eop & is_data_state & crc16_chk_bad;

    // Delay-line control for usb2_rx_buffer: once PID + 2 bytes have arrived, every
    // new byte pushes the oldest held byte out. That byte is payload; the last two
    // bytes (CRC16) stay in the delay line at eop.
    assign payload_byte_take = body_byte_valid & is_data_state;
    assign payload_push      = payload_byte_take & (pkt_byte_cnt >= 11'd3);

    // stuff_err in the PID byte: same cycle as the PID byte, or after it and before byte 2
    assign stuff_err_in_pid_byte = decode_cycle |
                                   ((state != S_EOP_WAIT) &
                                    (pkt_byte_cnt == 11'd1) & ~in_valid);

    // IGN masks the PHY flags.  rx_active is the final PHY status signal:
    // the PHY may present its final error indication in the cycle in which
    // rx_active falls.  in_active_d identifies that falling-edge cycle, so
    // capture the error before the FSM enters S_DONE.  No extra status-valid
    // interface signal is required; errors must not arrive after this cycle.
    assign in_ign_now  = decode_cycle ? (decoded_state == S_IGN) :
                         ((state == S_IGN) ||
                          ((state == S_EOP_WAIT) && (ended_in_state == S_IGN)));
    assign phy_flag_en = (in_active | in_eop | in_active_d) & ~in_ign_now;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pkt_pid          <= 4'd0;
            pkt_byte_cnt     <= 11'd0;
            payload_cnt      <= 11'd0;
            crc5             <= 5'h1F;
            crc16            <= 16'hFFFF;
            tok_byte1        <= 8'd0;
            tok_byte2_low    <= 3'd0;
            lat_pid_err      <= 1'b0;
            lat_stuff_err    <= 1'b0;
            lat_sync_err     <= 1'b0;
            lat_align_err    <= 1'b0;
            lat_line_err     <= 1'b0;
            lat_len_err      <= 1'b0;
            lat_stuff_in_pid <= 1'b0;
            lat_ovf_err      <= 1'b0;
            lat_abort        <= 1'b0;
            crc16_bad        <= 1'b0;
        end else begin
            //---------------- packet start
            if (decode_cycle) begin
                pkt_pid          <= in_byte[3:0];
                pkt_byte_cnt     <= 11'd1;
                payload_cnt      <= 11'd0;
                crc5             <= 5'h1F;
                crc16            <= 16'hFFFF;
                lat_pid_err      <= ~pid_check_ok;
                lat_len_err      <= 1'b0;
                lat_stuff_err    <= 1'b0;
                lat_sync_err     <= 1'b0;
                lat_align_err    <= 1'b0;
                lat_line_err     <= 1'b0;
                lat_stuff_in_pid <= 1'b0;
                lat_ovf_err      <= 1'b0;
                lat_abort        <= 1'b0;
                crc16_bad        <= 1'b0;
            end
            //---------------- one byte in a body state
            else if (body_byte_valid) begin
                if (pkt_byte_cnt != 11'h7FF) pkt_byte_cnt <= pkt_byte_cnt + 11'd1;
                case (state)
                    S_TOK_B1: begin                                // token / SOF byte 1
                        crc5      <= crc5_next;
                        tok_byte1 <= in_byte;
                    end
                    S_TOK_B2: begin                                // token / SOF byte 2
                        crc5          <= crc5_next;
                        tok_byte2_low <= in_byte[2:0];
                    end
                    S_TOK_END, S_HSHK: begin                       // extra byte: token > 3, handshake > 1
                        lat_len_err <= 1'b1;
                    end
                    S_DATA: begin                                  // data body
                        if (in_eop) crc16_bad <= crc16_chk_bad;    // EOP coincident with a body byte
                        if (payload_push) begin                    // oldest byte is payload
                            crc16 <= crc16_next;                   // payload only, CRC16 bytes are not fed
                            if (payload_cnt == 11'h7FF) lat_len_err <= 1'b1;   // counter would overflow
                            else                        payload_cnt <= payload_cnt + 11'd1;
                            if (~ctx_is_setup & ring_full) lat_ovf_err <= 1'b1;  // no room in the ring
                        end
                    end
                    default: ;
                endcase
            end
            //---------------- EOP: CRC16 is checked in this cycle, whether or not a byte is
            //                 valid concurrently. Re-seed the CRC engine after the check.
            if (in_eop) begin
                if (is_data_state && !body_byte_valid)
                    crc16_bad <= crc16_chk_bad;
                crc16 <= 16'hFFFF;
            end
            //---------------- PHY flags, latched in any state (set wins over the clear)
            if (phy_flag_en) begin
                if (in_stuff_err) begin
                    if (stuff_err_in_pid_byte) lat_stuff_in_pid <= 1'b1;
                    else                       lat_stuff_err    <= 1'b1;
                end
                if (in_sync_err)  lat_sync_err  <= 1'b1;
                if (in_align_err) lat_align_err <= 1'b1;
                if (in_line_err)  lat_line_err  <= 1'b1;
            end
            //---------------- abort: rx_active fell with no eop (ignored packets stay silent)
            if (pkt_abort && (state != S_IGN)) lat_abort <= 1'b1;


        end
    end

    // An error that already makes the packet unusable. Gates the payload write.
    //   hard: PID, sync, length, stuff-in-PID, ring overflow  - the packet is always dropped
    //   soft: PHY line error (line_err), bit-stuff, align (and CRC16, judged at eop)
    //         - the packet is dropped, except on isochronous endpoints, where it is
    //           still written and delivered (there is no retry)
    assign pkt_err_hard = lat_pid_err | lat_sync_err | lat_len_err | lat_stuff_in_pid | lat_ovf_err;
    assign pkt_err_soft = in_rx_err | in_line_err | lat_stuff_err | lat_align_err | lat_line_err;
    assign iso_rx       = ~ctx_is_setup & (ep_type == 2'b01);
    assign pkt_err_any  = pkt_err_hard | (pkt_err_soft & ~iso_rx);

    //--------------------------------------------------------------------------
    // Error calculation and packet verdict, evaluated in DONE on the whole packet
    //--------------------------------------------------------------------------
    assign verdict_done = (state == S_DONE);

    assign ended_tok_end = (ended_in_state == S_TOK_END);
    assign ended_sof     = ended_tok_end & (pkt_pid == PID_SOF);
    assign ended_token   = ended_tok_end & (pkt_pid != PID_SOF);
    assign ended_data    = (ended_in_state == S_DATA);
    assign ended_ack     = (ended_in_state == S_HSHK) & (pkt_pid == PID_ACK);
    assign ended_ignored = (ended_in_state == S_IGN);
    assign ended_short   = (ended_in_state == S_TOK_B1) || (ended_in_state == S_TOK_B2);  // eop before byte 3 (false or early eop)

    // The token address is checked against set_address in this block.
    // Endpoint, type and max-packet-size filtering remains with block 10 / the TX side.

    // stuff error in the PID byte: packet is ignored (Table 8-8); PID error has priority
    assign ign_stuff_in_pid = lat_stuff_in_pid & ~lat_pid_err;

    // length rules
    //   pkt_byte_cnt counts the PID, so a data packet needs at least 3 bytes (PID + CRC16)
    // qualified with verdict_done: ended_in_state is the previous packet's end state until the
    // new packet ends, while pkt_byte_cnt restarts at the new packet's PID. Outside DONE the two
    // disagree and would give a one-clock false pulse.
    // PID is included in pkt_byte_cnt; a DATA packet needs at least PID + 2 CRC bytes.
    assign data_too_short = verdict_done & ended_data & (pkt_byte_cnt < 11'd3);
    assign setup_len_bad  = ended_data & ctx_is_setup & (payload_cnt != 11'd8);   // SETUP data is exactly 8 bytes

    // maximum payload per speed (CRC16 not counted); the real per-endpoint max packet size is
    // checked by block 10.   low speed: 8   full speed: 1023   high / eUSB2V2: 1024
    assign payload_len_max = speed_is_ls ? 11'd8 : (speed == 2'b01) ? 11'd1023 : 11'd1024;
    assign data_too_long = ended_data & (payload_cnt > payload_len_max);

    // buffer room: a good packet that needs a descriptor and finds the FIFO full is dropped
    assign flag_ovf = verdict_done & desc_full & (ended_token | ended_data | ended_ack);

    // the eight flags: 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop
    // ("ignored" is not a flag bit: it is reported by rx_pkt_ign alone)
    //
    // False eop (bit 7): the packet ended before it could be complete - a token / SOF with
    // fewer than 3 bytes, or a data packet shorter than PID + CRC16. The structure alone
    // proves the eop was early. It always comes together with the len flag (bit 5) and
    // rx_pkt_err. A false eop inside a long data packet cannot be told from a corrupted
    // packet; it is reported by crc16 / len / align as before.
    // A packet that is ignored (stuff error in PID) never reports it.
    assign flag_sync  = lat_sync_err;
    assign flag_pid   = lat_pid_err;
    assign flag_crc5  = ended_tok_end & (crc5 != 5'b01100);
    assign flag_crc16 = ended_data & ~data_too_short & crc16_bad;
    assign flag_stuff = lat_stuff_err;
    assign flag_len   = lat_len_err | ended_short | data_too_short | setup_len_bad |
                        data_too_long | lat_ovf_err | flag_ovf | lat_abort;
    assign flag_align = lat_align_err;
    // line_err: own flag bit. Latched during the packet; a line_err seen in the DONE cycle
    // (not the next packet's decode cycle) still belongs to this packet.
    assign flag_line  = lat_line_err | (in_line_err & ~decode_cycle);
    assign flag_ign   = ended_ignored | ign_stuff_in_pid;   // internal: selects rx_pkt_ign
    assign flag_false_eop = verdict_done & (ended_short | data_too_short) & ~ign_stuff_in_pid;

    // PHY error line (rx_err) with no individual flag set: still an error, report it as align
    // (the PHY reports a partial byte or line fault, a false eop often lands here).
    // ~decode_cycle: when the next packet's PID byte is decoded in this very DONE cycle,
    // in_rx_err belongs to that new packet and must not hit this verdict.
    assign err_flags_comb = {ign_stuff_in_pid ? 1'b0 : flag_line,                  // 8 line
                             flag_false_eop,                                       // 7 false eop
                             ign_stuff_in_pid ? 7'b0 :
                                 {flag_align | (in_rx_err & ~decode_cycle &
                                                ~(lat_sync_err | lat_stuff_err | lat_align_err)),
                                  flag_len, flag_stuff, flag_crc16, flag_crc5, flag_pid, flag_sync}};

    // bit 7 (false eop) always comes with len, so it is left out of the error OR
    // Compare only after the device address register has been programmed.
    assign flag_addr_mismatch = verdict_done & ended_token & set_addr_valid &
                                (tok_byte1[6:0] != set_address);
    // Endpoint check. Judged only on an otherwise good token / data packet for this
    // device, so the endpoint number can be trusted. Not for SOF or ACK.
    assign flag_ep_err = verdict_done & (ended_token | ended_data) & ~flag_ign &
                         ~(|{err_flags_comb[8], err_flags_comb[6:0]}) & ~flag_addr_mismatch &
                         ~endpoint_enable[info_ep];
    assign verdict_err       = verdict_done & ((|{err_flags_comb[8], err_flags_comb[6:0]}) |
                                               flag_addr_mismatch | flag_ep_err);
    assign verdict_ign       = verdict_done & ~verdict_err & flag_ign;
    assign verdict_good      = verdict_done & ~verdict_err & ~verdict_ign;

    assign verdict_pkt_valid = verdict_good & (ended_token | ended_data | ended_ack);   // not for SOF
    assign verdict_sof_valid = verdict_good & ended_sof;

    // Data toggle check (USB 2.0 section 8.6). A repeat of an accepted packet (the
    // host missed our ACK) is discarded, but must still be ACKed. PID[3] is the toggle.
    assign dup_drop      = verdict_pkt_valid & ended_data & ~ctx_is_setup &
                           ~iso_rx & (pkt_pid[3] != exp_toggle[info_ep]);

    // No space: discard the data. This is not a packet error (tx_err stays low and
    // tx_pid_valid still pulses, so the TX side can answer NAK). SETUP is exempt.
    assign space_drop    = verdict_pkt_valid & ended_data & ~ctx_is_setup &
                           ~ep_space_available & ~dup_drop;
    // Isochronous data with only CRC16 [3], stuff [4], align [6] or line [8] errors is
    // delivered anyway. tx_err and rx_err_flags still report it. Sync, PID, CRC5,
    // length / overflow and false EOP errors always drop the packet.
    assign iso_bad_deliver = verdict_err & ended_data & iso_rx & ~flag_ign &
                             ~(|{err_flags_comb[7], err_flags_comb[5], err_flags_comb[2:0]}) &
                             endpoint_enable[info_ep] & ep_space_available;
    assign pkt_deliver     = (verdict_pkt_valid & ~space_drop & ~dup_drop) | iso_bad_deliver;

    // commands for usb2_rx_buffer
    assign pkt_drop     = pkt_abort | (verdict_err & ~iso_bad_deliver) | verdict_ign | space_drop | dup_drop;
    assign data_commit  = pkt_deliver & ended_data & ~ctx_is_setup;
    assign setup_start  = verdict_pkt_valid & ended_data &  ctx_is_setup;

    // Expected toggle: SETUP forces DATA1, each accepted packet flips it,
    // and a disabled endpoint goes back to DATA0.
    always_comb begin
        exp_toggle_next = exp_toggle;
        if (setup_start)      exp_toggle_next[info_ep] = 1'b1;
        else if (data_commit) exp_toggle_next[info_ep] = ~exp_toggle[info_ep];
        exp_toggle_next = exp_toggle_next & endpoint_enable;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) exp_toggle <= 16'd0;
        else        exp_toggle <= exp_toggle_next;
    end

    // descriptor content: a data packet takes address / endpoint / type from the token context
    assign info_pid      = pkt_pid;
    assign info_ep       = ended_data ? ctx_ep   : {tok_byte2_low, tok_byte1[7]};
    assign info_is_data  = ended_data;
    assign info_is_setup = ended_data & ctx_is_setup;
    assign info_len      = payload_cnt;

    //--------------------------------------------------------------------------
    // Token context: set by an accepted OUT or SETUP; at speed 11 a good MDATA sets it again
    //--------------------------------------------------------------------------
    assign token_ctx_set = verdict_pkt_valid & ended_token & ((pkt_pid == PID_OUT) | (pkt_pid == PID_SETUP));
    assign mdata_ctx_set = verdict_pkt_valid & ended_data & speed_is_hsx & (pkt_pid == PID_MDATA);
    assign ctx_set_now   = token_ctx_set | mdata_ctx_set;
    assign ctx_set_setup = token_ctx_set & (pkt_pid == PID_SETUP);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctx_valid    <= 1'b0;
            ctx_is_setup <= 1'b0;
            ctx_ep       <= 4'd0;
        end else begin
            if (data_timeout) ctx_valid <= 1'b0;
            if (ctx_set_now)  ctx_valid <= 1'b1;
            if (token_ctx_set) begin
                ctx_is_setup <= (pkt_pid == PID_SETUP);
                ctx_ep       <= {tok_byte2_low, tok_byte1[7]};
            end
            if (decode_cycle) ctx_valid <= 1'b0;      // single use: every sop consumes it
        end
    end

    //--------------------------------------------------------------------------
    // Handshake information for the TX side.
    //
    // Token/data verdicts retain the normal S_DONE timing. A Host ACK is a
    // one-byte handshake, so its packet-level checks are complete as soon as
    // rx_active falls after the final PHY status cycle. Accept that ACK in
    // S_EOP_WAIT on the rx_active-low cycle rather than waiting for S_DONE.
    //
    // Keep verdict_done unchanged: changing it would move token/data/SOF and
    // buffer descriptor timing as well. ack_early_seen suppresses the normal
    // S_DONE ACK path after an early acceptance, preventing a 2-cycle tx_ack.
    //--------------------------------------------------------------------------
    assign tx_pid_valid = verdict_done;          // every packet that reaches S_DONE, good or bad
    assign tx_pkt_good  = verdict_pkt_valid & (ended_token | ended_data);

    assign ack_eop_complete = (state == S_EOP_WAIT) & ~in_active;

    // Match the error/ignore conditions that can invalidate an ACK in the
    // normal verdict path. ACK has no CRC5/CRC16 check. desc_full is included
    // because flag_ovf rejects an ACK when its descriptor cannot be queued.
    // Raw PHY indications are included combinationally on the rx_active-fall
    // cycle; the same indications are also latched by phy_flag_en above for
    // the normal S_DONE verdict used by token and DATA packets.
    assign ack_early_error = lat_sync_err | lat_pid_err | lat_len_err |
                             lat_stuff_err | lat_stuff_in_pid | lat_align_err |
                             lat_line_err | lat_ovf_err | desc_full |
                             in_rx_err | in_line_err;

    assign ack_early_accept = ack_eop_complete & ended_ack & ~ack_early_error;

    // Suppress the later S_DONE indication if this ACK was already accepted
    // in S_EOP_WAIT. Clear the suppression bit after the S_DONE cycle.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_early_seen <= 1'b0;
        end else if (ack_early_accept) begin
            ack_early_seen <= 1'b1;
        end else if ((state == S_DONE) || decode_cycle) begin
            ack_early_seen <= 1'b0;
        end
    end

    // tx_ack reports a HOST->DEVICE ACK reception, not a device ACK request.
    assign host_ack_accept = ack_early_accept |
                             (verdict_pkt_valid & ended_ack & ~ack_early_seen);
    assign tx_ack = host_ack_accept;

    // CHANGE: tx_err is now a state decode. S_ERROR is entered one clock after every
    // S_DONE (unless a new sop was decoded in the S_DONE cycle), so tx_err is a
    // one-cycle pulse. rx_err_flags is already valid in S_DONE and still the same in
    // S_ERROR, and says whether the packet was actually bad.
    assign tx_err = (state == S_ERROR);

    //--------------------------------------------------------------------------
    // Error outputs. rx_err_flags holds the SAME value in S_DONE and in the
    // cycle after it (S_ERROR, or the first cycle of a back-to-back packet):
    //   - err_flags_now : the flags of the packet, evaluated in S_DONE
    //   - err_flags_q   : err_flags_now registered, so it repeats one cycle later
    //   - rx_err_flags  : err_flags_now while in S_DONE, err_flags_q afterwards
    // tx_pid_valid (S_DONE) and tx_err (S_ERROR) therefore both see valid flags.
    //   - rx_err_flags[10] is set for a token address mismatch against set_address.
    //   - rx_err_flags[9] (timeout_err) is set only when the DATA-after-OUT/SETUP
    //     turn-around timer expires. There is no Host-ACK response timeout here.
    //     It gives no tx_err pulse: there is no packet to judge. It is a one-cycle
    //     pulse that appears one clock after the timeout.
    //--------------------------------------------------------------------------
    logic [11:0] err_flags_now, err_flags_q;

    always_comb begin
        err_flags_now = 12'd0;
        if (timeout_err)                                   err_flags_now[9]   = 1'b1;
        if (verdict_err)                                   err_flags_now[8:0] = err_flags_comb;
        if (verdict_done && ended_token && set_addr_valid) err_flags_now[10]  = (tok_byte1[6:0] != set_address);
        if (flag_ep_err)                                   err_flags_now[11]  = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) err_flags_q <= 12'd0;
        else        err_flags_q <= err_flags_now;
    end

    assign rx_err_flags = verdict_done ? err_flags_now : err_flags_q;

    //--------------------------------------------------------------------------
    // SOF outputs
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sof_valid <= 1'b0;
        end else begin
            rx_sof_valid <= verdict_sof_valid;
        end
    end

    //--------------------------------------------------------------------------
    // Host response tracking
    //   - A good ACK is taken whenever it arrives (tx_ack) and remembered in ack_rcvd.
    //   - A good IN token starts a new transaction: ack_rcvd is cleared.
    //   - rsp_expected (end of the host-response window) with no good ACK received
    //     for this transaction sets the internal rsp_timeout status.
    //     A good ACK in the same cycle as rsp_expected still wins.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_rcvd    <= 1'b0;
            rsp_timeout <= 1'b0;
        end else begin
            rsp_timeout <= rsp_expected & ~ack_rcvd & ~host_ack_accept;
            if (rsp_expected)                                                  ack_rcvd <= 1'b0;
            if (verdict_pkt_valid & ended_token & (pkt_pid == PID_IN))         ack_rcvd <= 1'b0;
            if (host_ack_accept)                                               ack_rcvd <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // DATA-after-token turn-around timer (USB 2.0 Section 8.7.2).
    // data_wait is armed from the token verdict in DONE, one clk after token EOP;
    // preload data_cnt=1 below to account for that internal verdict pipeline cycle.
    // Host ACK / response timeout are handled separately.
    //--------------------------------------------------------------------------
    assign turnaround_limit = (speed == 2'b00) ? 11'(LIM_LS) :
                              (speed == 2'b01) ? 11'(LIM_FS) :
                              (speed == 2'b10) ? 11'(LIM_HS) : 11'(LIM_HSX);

    assign data_timeout = data_wait & (data_cnt >= turnaround_limit);
    assign rx_data_tmo = data_timeout & ~decode_cycle;
    assign timeout_err = rx_data_tmo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_wait        <= 1'b0;
            data_cnt         <= 11'd0;
        end else begin
            // data wait: starts at the verdict of an accepted OUT/SETUP (or MDATA at speed 11)
            if (ctx_set_now) begin
                data_wait <= 1'b1;
                data_cnt  <= 11'd1; // compensate DONE/verdict being one clk after token EOP
            end else if (data_timeout) begin
                data_wait <= 1'b0;
            end else if (data_wait) begin
                data_cnt  <= data_cnt + 11'd1;
            end
            // DATA-after-OUT/SETUP turnaround timer ends when the next packet
            // begins. This timer is unrelated to the IN response context.
            if (decode_cycle) begin
                data_wait <= 1'b0;
            end
        end
    end

endmodule*/



// USB 2.0 Device RX protocol FSM.
// This block validates received packets and reports a received Host ACK.
// It does NOT itself drive an ACK/NAK/STALL onto D+/D-; the endpoint/TX
// controller must choose the response after endpoint acceptance is known.
//
// PHY timing update: after EOP, rx_active remains asserted for one final
// status/error-reporting cycle. The FSM therefore waits in S_EOP_WAIT until
// rx_active deasserts before evaluating or delivering the packet. A one-byte
// handshake with SOP and EOP in the same cycle follows the same wait path.
//
// CHANGE: every packet now goes S_DONE -> S_ERROR -> S_IDLE (S_ERROR is no longer
// reached only on a bad verdict). tx_err = (state == S_ERROR), a one-cycle pulse
// one clock after S_DONE. rx_err_flags is valid in S_DONE and the same in S_ERROR.
module usb2_rx_fsm_err #(
    // Timer clock is 60 MHz. USB2 bit-times per timer clock:
    //   LS: 40 clocks/bit, FS: 5 clocks/bit, HS: 8 bits/clock.
    // LS/FS use 17 bit times (inside the required [16,18) timeout window).
    // HS uses 816 bit times (the latest permitted timeout boundary).
    // HSX is an eUSB2V2 extension, not part of the USB 2.0 timing requirements.
    parameter int LIM_LS  = 17 * 40,  // 680 clocks = 17 low-speed bit times
    parameter int LIM_FS  = 17 * 5,   // 85 clocks  = 17 full-speed bit times
    parameter int LIM_HS  = 816 / 8,  // 102 clocks = 816 high-speed bit times
    parameter int LIM_HSX = 60        // eUSB2V2 extension: 1 us at 60 MHz
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic [6:0]  set_address,      // current USB device address
    input  logic        set_addr_valid,   // set_address is programmed and valid
    input  logic [15:0] endpoint_enable,  // bit n = 1: endpoint n is enabled
    input  logic        ep_space_available, // 1: RX space available for this data packet
    input  logic [1:0]  ep_type,          // type of the current OUT endpoint: 00 ctrl, 01 iso, 10 bulk, 11 intr
    // Host-response event from the TX side (one-cycle pulse).
    // A good Host ACK is accepted whenever it arrives; no response-timeout
    // output is provided by this FSM.
    input  logic        rsp_expected,

    // ---- PHY
    input  logic        sop,
    input  logic        eop,
    input  logic        rx_active,
    input  logic [7:0]  rx_byte,
    input  logic        rx_byte_valid,
    input  logic        stuff_err,
    input  logic        sync_err,
    input  logic        align_err,
    input  logic        line_err,        // PHY line error (reported as rx_err_flags[8])


    // ---- status from usb2_rx_buffer
    input  logic        ring_full,       // payload ring has no room for another byte
    input  logic        desc_full,       // descriptor FIFO has no room

    // ---- to usb2_rx_buffer: payload handling
    output logic [7:0]  in_byte,             // PHY byte (not registered; the buffer delay line must register it)
    output logic        payload_byte_take,   // a byte enters the 2-byte delay line
    output logic        payload_push,        // oldest delay-line byte is payload
    output logic [10:0] payload_cnt,         // payload bytes of this packet (CRC16 not counted)
    output logic        pkt_err_any,         // packet already unusable: gate the ring write
    output logic        ctx_is_setup,        // current data packet belongs to a SETUP token
    output logic        pkt_drop,            // abort / error / ignore: roll the ring back
    output logic        data_commit,         // good non-SETUP data packet: keep its payload
    output logic        setup_start,         // good SETUP data packet: stream 8 setup bytes

    // ---- to usb2_rx_buffer: descriptor
    output logic        verdict_done,        // FSM is in DONE
    output logic        pkt_deliver,         // queue a descriptor: good token / data / ACK
    output logic [3:0]  info_pid,
    output logic [3:0]  info_ep,
    output logic        info_is_data,
    output logic        info_is_setup,
    output logic [10:0] info_len,

    // ---- to TX side
    output logic        bt_pid_valid,        // 1 clk, one cycle after rx_byte (PID byte): PID check good
    output logic        tx_pid_valid,
 //   output logic        tx_pkt_good,         // S_DONE and a good token / data packet: use this to build a handshake
    output logic        tx_ack,              // valid (error-free) ACK received from the HOST
    output logic        tx_err,              // 1 clk, high in S_ERROR (one clock after every S_DONE)

    // ---- error reporting
    output logic [11:0] rx_err_flags,        // [11] endpoint disabled, [10] address mismatch, [9] timeout, [8:0] packet errors

    // ---- SOF
    output logic        rx_sof_valid
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    // One state per packet-type phase (PID[1:0] group decides the format):
    //   token / SOF (01): S_TOK_B1 -> S_TOK_B2 -> S_TOK_END   (3 bytes, CRC5)
    //   data        (11): S_DATA                              (PID + payload + CRC16)
    //   handshake   (10): S_HSHK                              (PID only; extra byte = len error)
    // The exact PID (OUT/IN/SETUP/PING/SOF, DATA0/1/2/M, ACK) is kept in pkt_pid.
    localparam logic [3:0] S_IDLE    = 4'd0,
                           S_TOK_B1  = 4'd1,   // token PID seen, waiting for byte 1 (addr/ep[0] or frame[7:0])
                           S_TOK_B2  = 4'd2,   // waiting for byte 2 (ep[3:1]+crc5 or frame[10:8]+crc5)
                           S_TOK_END = 4'd3,   // both token bytes seen: only eop is legal
                           S_DATA    = 4'd4,   // data packet body
                           S_HSHK    = 4'd5,   // handshake (ACK): only eop is legal
                           S_IGN     = 4'd6,
                           S_PID_ERR = 4'd7,
                           S_DONE    = 4'd8,
                           S_ERROR   = 4'd9,
                           S_EOP_WAIT = 4'd10;

    localparam logic [3:0] PID_OUT   = 4'b0001,
                           PID_IN    = 4'b1001,
                           PID_SETUP = 4'b1101,
                           PID_PING  = 4'b0100,
                           PID_SOF   = 4'b0101,
                           PID_DATA0 = 4'b0011,
                           PID_DATA1 = 4'b1011,
                           PID_DATA2 = 4'b0111,
                           PID_MDATA = 4'b1111,
                           PID_ACK   = 4'b0010;

    //--------------------------------------------------------------------------
    // Declarations
    //--------------------------------------------------------------------------

    // PHY inputs ("in_*", direct, not registered)
    logic        in_sop, in_eop, in_active, in_active_d, in_valid;
    logic        in_stuff_err, in_sync_err, in_align_err, in_line_err, in_rx_err;
    logic        eop_seen;
    logic        pkt_abort;

    // FSM
    logic [3:0]  state, state_next, ended_in_state;
    logic        in_body_state, decode_cycle;
    logic [3:0]  decoded_state;
    logic [1:0]  pid_grp;                // PID[1:0]: 01 token, 11 data, 10 handshake, 00 special
    logic [3:0]  state_after_byte;       // state this body byte moves the FSM to (eop on last byte)
    logic        rx_crc16_err;
    // per-packet registers
    logic [3:0]  pkt_pid;
    logic [10:0] pkt_byte_cnt;           // counts the PID too, saturates at 2047
    logic [4:0]  crc5, crc5_next;
    logic [15:0] crc16, crc16_next;
    logic [15:0] byte_sr;                // newest two bytes, current one included (same cycle as rx_byte): [15:8] previous, [7:0] current
    logic [15:0] byte_hist;              // registered history: the two bytes before the current one, [15:8] older, [7:0] newer
    logic [15:0] crc_pair;               // the two CRC16 bytes as they arrive: {second, first}
    logic [15:0] crc16_final;            // CRC16 engine after the payload AND the 16 CRC16 bits
    logic        crc16_chk_bad;          // comb: received CRC16 != computed, valid on the last byte
    logic        crc16_bad;              // latched at eop, used by the verdict in DONE
    logic [7:0]  tok_byte1;              // token byte 1: {ENDP[0], ADDR[6:0]} / frame[7:0]
    logic [2:0]  tok_byte2_low;          // token byte 2 [2:0]: ENDP[3:1] / frame[10:8]

    // error latches
    logic        lat_pid_err, lat_stuff_err, lat_sync_err, lat_align_err;
    logic        lat_len_err, lat_stuff_in_pid, lat_ovf_err, lat_line_err;
    logic        lat_abort;               // rx_active fell without eop: packet aborted
logic        tx_pkt_good;
    // token context
    logic        ctx_valid;
    logic [3:0]  ctx_ep;
    logic        ctx_set_now, ctx_set_setup;
    logic        ctx_valid_eff, ctx_setup_eff;

    // DATA-after-token turnaround timer.
    // Host response context is handled by a dedicated, explicit FSM below.
    logic        data_wait;

    // Host ACK / response-timeout tracking (see end of file).
    // rsp_timeout remains an internal status; it is not an FSM output port.
    logic       ack_rcvd;
    logic       rsp_timeout;
    logic       host_ack_accept;
    logic       ack_eop_complete;
    logic       ack_early_error;
    logic       ack_early_accept;
    logic       ack_early_seen;
    logic [10:0] data_cnt;
    logic [10:0] turnaround_limit;
    logic        data_timeout, rx_data_tmo;
    logic        timeout_err;                  // DATA-after-token timeout only

    // verdict
    logic        ended_tok_end, ended_sof, ended_token, ended_data, ended_ack, ended_ignored, ended_short;
    logic        ign_stuff_in_pid;
    logic        flag_sync, flag_pid, flag_crc5, flag_crc16, flag_stuff, flag_len, flag_align, flag_line, flag_ign;
    logic        flag_false_eop;
    logic        flag_ovf;
    logic        data_too_short, setup_len_bad, data_too_long;
    logic [10:0] payload_len_max;
    logic [10:0] type_mps;               // largest legal payload for this endpoint type and speed
    // Max packet size per transfer type (USB 2.0 sections 5.5.3, 5.6.3, 5.7.3, 5.8.3):
    //   control  : LS 8    FS 64    HS 64
    //   isochron.: FS 1023 HS 1024  (no LS)
    //   bulk     : FS 64   HS 512   (no LS)
    //   interrupt: LS 8    FS 64    HS 1024
    // The exact per-endpoint wMaxPacketSize still belongs to block 10; this is the
    // protocol ceiling that no endpoint of that type may exceed.
    localparam logic [10:0] CTRL_MPS_LS = 11'd8,    CTRL_MPS_FS = 11'd64,   CTRL_MPS_HS = 11'd64;
    localparam logic [10:0] ISO_MPS_FS  = 11'd1023, ISO_MPS_HS  = 11'd1024;
    localparam logic [10:0] BULK_MPS_FS = 11'd64,   BULK_MPS_HS = 11'd512;
    localparam logic [10:0] INT_MPS_LS  = 11'd8,    INT_MPS_FS  = 11'd64,   INT_MPS_HS  = 11'd1024;
    logic [8:0]  err_flags_comb;         // combinational packet flags (bits 0..8), part of rx_err_flags
    logic        verdict_err, verdict_ign, verdict_good, verdict_sof_valid, verdict_pkt_valid;
    logic        pkt_err_hard, pkt_err_soft;
    logic        token_ctx_set, mdata_ctx_set;
    logic        flag_addr_mismatch;
    logic        flag_ep_err;            // token / data aimed at a disabled endpoint
    logic        space_drop;             // good OUT data, but the endpoint has no space
    logic        iso_rx;                 // data packet being received is for an isochronous endpoint
    logic        iso_bad_deliver;        // damaged isochronous data that is still delivered
    logic        dup_drop;               // good OUT data with the wrong toggle: already received
    logic [15:0] exp_toggle, exp_toggle_next;  // per OUT endpoint: 0 expect DATA0, 1 expect DATA1

    // misc
    logic        speed_is_ls, speed_is_hs, speed_is_hsx;
    logic        body_byte_valid, is_data_state;
    logic        pid_check_ok;
    logic        phy_flag_en, in_ign_now, stuff_err_in_pid_byte;

    assign speed_is_ls  = (speed == 2'b00);
    assign speed_is_hs  = speed[1];
    assign speed_is_hsx = (speed == 2'b11);

    //--------------------------------------------------------------------------
    // Byte intake and framing: PHY inputs are used directly (no input register).
    // Only in_active_d and eop_seen are registers: they need the previous cycle.
    //--------------------------------------------------------------------------
    assign in_sop       = sop;
    assign in_eop       = eop;
    assign in_active    = rx_active;
    assign in_valid     = rx_byte_valid & rx_active;
    assign in_byte      = rx_byte;
    assign in_stuff_err = stuff_err;
    assign in_sync_err  = sync_err;
    assign in_align_err = align_err;
    assign in_line_err  = line_err;
    assign in_rx_err    = stuff_err | sync_err | align_err;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_active_d <= 1'b0;
            eop_seen    <= 1'b0;
        end else begin
            in_active_d <= in_active;
            // FIX: a one-byte packet has sop and eop in the same cycle; that eop counts
            if (in_sop)      eop_seen <= in_eop;
            else if (in_eop) eop_seen <= 1'b1;
        end
    end

    // rx_active fell and no eop came (in that cycle or before): aborted packet
    assign pkt_abort = in_active_d & ~in_active & ~in_eop & ~eop_seen & in_body_state;

    //--------------------------------------------------------------------------
    // PID check (8.3.1): upper nibble = complement of lower nibble; the undefined
    // value 0000 (byte F0h passes the check bits) is also an error.
    //--------------------------------------------------------------------------
    assign pid_check_ok = (in_byte[7:4] == ~in_byte[3:0]) && (in_byte[3:0] != 4'b0000);

    // decode_cycle is now the cycle of rx_byte itself (no input register), so the
    // PID check result is registered here: bt_pid_valid pulses one clock after rx_byte.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) bt_pid_valid <= 1'b0;
        else        bt_pid_valid <= decode_cycle & pid_check_ok;
    end

    //--------------------------------------------------------------------------
    // Receive FSM
    //--------------------------------------------------------------------------
    assign in_body_state = (state != S_IDLE) && (state != S_DONE) && (state != S_ERROR);

    // A sop in IDLE, DONE or ERROR is decoded in that cycle (section 5.8.5).
    // S_EOP_WAIT is deliberately excluded: no new packet is accepted until the
    // PHY drops rx_active after its final status/error-reporting cycle.
    assign decode_cycle = in_sop & in_valid & ~in_body_state;

    // context as seen by the decode cycle: a token accepted in this very DONE cycle counts
    assign ctx_valid_eff = ctx_valid | ctx_set_now;
    assign ctx_setup_eff = ctx_set_now ? ctx_set_setup   : ctx_is_setup;

    // PID decode, section 5.8.2. The PID group (PID[1:0]) decides the packet format:
    // 01 token (3 bytes), 10 handshake (1 byte), 11 data (variable), 00 special.
    assign pid_grp = in_byte[1:0];
    always_comb begin
        decoded_state = S_IGN;
        if (!pid_check_ok) begin
            decoded_state = S_PID_ERR;
        end else begin
            case (pid_grp)
                2'b01: begin                                   // TOKEN group (+ SOF)
                    case (in_byte[3:0])
                        PID_OUT, PID_IN, PID_SETUP: decoded_state = S_TOK_B1;
                        PID_SOF:                    decoded_state = speed_is_ls ? S_IGN : S_TOK_B1;
                        default:                    decoded_state = S_IGN;
                    endcase
                end
                2'b11: begin                                   // DATA group
                    case (in_byte[3:0])
                        PID_DATA0: decoded_state = ctx_valid_eff                                  ? S_DATA : S_IGN;
                        PID_DATA1: decoded_state = (ctx_valid_eff & ~ctx_setup_eff)               ? S_DATA : S_IGN;
                        PID_DATA2: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA : S_IGN;
                        PID_MDATA: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA : S_IGN;
                        default:   decoded_state = S_IGN;
                    endcase
                end
                2'b10: begin                                   // HANDSHAKE group
                    // A device only ever receives ACK from the host; it is accepted
                    // whenever it arrives. NAK / STALL / NYET are device-to-host: ignored.
                    decoded_state = (in_byte[3:0] == PID_ACK) ? S_HSHK : S_IGN;
                end
                default: begin                                 // SPECIAL group: PING (HS only), PRE/ERR, SPLIT
                    decoded_state = (in_byte[3:0] == PID_PING && speed_is_hs) ? S_TOK_B1 : S_IGN;
                end
            endcase
        end
    end

    // State the FSM reaches once the byte being received in this cycle is consumed.
    // Used when eop arrives together with the last byte of the packet.
    always_comb begin
        case (state)
            S_TOK_B1: state_after_byte = S_TOK_B2;
            S_TOK_B2: state_after_byte = S_TOK_END;
            default:  state_after_byte = state;
        endcase
    end

    // next state
    // A one-byte packet (e.g. Host ACK) can have SOP and EOP with the PID.
    // It also waits in S_EOP_WAIT for the PHY's final status cycle.
    always_comb begin
        state_next = state;
        case (state)
            S_IDLE: begin
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            S_DONE: begin
                // CHANGE: always go to S_ERROR after S_DONE (was: verdict_err ? S_ERROR : S_IDLE).
                // A sop decoded in this very cycle still takes priority, so back-to-back
                // packets are not lost (tx_err does not pulse for the finished packet then).
                state_next = S_ERROR;
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            S_ERROR: begin
                state_next = S_IDLE;
                if (decode_cycle)
                    state_next = in_eop ? S_EOP_WAIT : decoded_state;
            end
            // EOP has been observed. Keep the packet context alive until the
            // PHY completes its final rx_active status cycle. Error indications
            // in that cycle are latched before the packet verdict is evaluated.
            S_EOP_WAIT: begin
                if (!in_active)
                    state_next = S_DONE;
            end
            default: begin                      // every body state
                if (pkt_abort)      state_next = S_DONE;   // abort also goes DONE -> ERROR -> IDLE
                else if (in_eop)    state_next = S_EOP_WAIT;
                else if (in_valid) begin
                    state_next = state_after_byte;
                end
            end
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            ended_in_state <= S_IDLE;
        end else begin
            state <= state_next;
            // Capture the packet's ending state only on the first EOP cycle.
            // While waiting for rx_active to fall, EOP may remain asserted;
            // do not overwrite the saved packet state with S_EOP_WAIT.
            if (in_body_state && (state != S_EOP_WAIT) && in_eop && !pkt_abort) begin
                ended_in_state <= in_valid ? state_after_byte : state;
            end
            // FIX: one-byte packet (sop and eop in the same cycle): it ended in the
            // state its PID decodes to (S_HSHK for a Host ACK)
            else if (decode_cycle && in_eop) begin
                ended_in_state <= decoded_state;
            end
            // aborted packet (no eop): keep the state it died in so the DONE verdict
            // does not use the previous packet's end state
            else if (pkt_abort) begin
                ended_in_state <= state;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-packet datapath
    //   - pkt_byte_cnt counts the PID too and saturates at 2047
    //   - CRC engines are seeded at the decode cycle; the PID is never included
    //   - token fields are held in shadow registers and used only after the CRC5 check
    //--------------------------------------------------------------------------
    assign body_byte_valid = in_valid & in_body_state & (state != S_EOP_WAIT);
    assign is_data_state   = (state == S_DATA);

    // CRC5: x^5 + x^2 + 1, bits fed LSB first. CRC16: x^16 + x^15 + x^2 + 1.
    always_comb begin
        crc5_next  = crc5;
        crc16_next = crc16;
        for (int i = 0; i < 8; i++) begin
            crc5_next  = {crc5_next[3:0], 1'b0}   ^ ((crc5_next[4]   ^ in_byte[i]) ? 5'b00101   : 5'b00000);
            crc16_next = {crc16_next[14:0], 1'b0} ^ ((crc16_next[15] ^ byte_hist[8+i]) ? 16'h8005   : 16'h0000);
        end
    end

    // Byte history. Every body byte shifts in; the PID byte is never stored.
    // When a byte arrives, byte_hist[15:8] is the oldest of the two held bytes
    // (the one leaving as payload), byte_hist[7:0] the previous byte.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)               byte_hist <= 16'd0;
        else if (body_byte_valid) byte_hist <= {byte_hist[7:0], in_byte};
    end

    // byte_sr: the 16-bit pair is valid in the same cycle as rx_byte, current byte included
    assign byte_sr = {byte_hist[7:0], in_byte};

    // CRC16 engine = payload only: a byte enters it when it leaves the 2-byte history
    // (payload_push). The final two bytes in the history are the received CRC16.
    // EOP may be coincident with the final byte OR may arrive in the following cycle.
    // Select the CRC pair and CRC accumulator accordingly so both PHY timings work.
    // byte_hist[15:8] is the older byte and byte_hist[7:0] is the newer byte.
    always_comb begin
        if (body_byte_valid) begin
            // Current byte is the second CRC byte; byte_hist[7:0] is the first.
            crc_pair = {in_byte, byte_hist[7:0]};
            crc16_final = payload_push ? crc16_next : crc16;
        end else begin
            // EOP is in a separate cycle; both CRC bytes are already in byte_hist.
            crc_pair = {byte_hist[7:0], byte_hist[15:8]};
            crc16_final = crc16;
        end
        for (int i = 0; i < 16; i++) begin
            crc16_final = {crc16_final[14:0], 1'b0} ^
                          ((crc16_final[15] ^ crc_pair[i]) ? 16'h8005 : 16'h0000);
        end
    end
    // pkt_byte_cnt includes PID. If EOP is separate, it already includes all body
    // bytes; if EOP coincides with the final byte, that byte is not counted yet.
    assign crc16_chk_bad = (crc16_final != 16'h800D) |
                           (body_byte_valid ? (pkt_byte_cnt < 11'd2) : (pkt_byte_cnt < 11'd3));

    // Check CRC at EOP even when rx_byte_valid is low in the EOP cycle.
    assign rx_crc16_err = in_eop & is_data_state & crc16_chk_bad;

    // Delay-line control for usb2_rx_buffer: once PID + 2 bytes have arrived, every
    // new byte pushes the oldest held byte out. That byte is payload; the last two
    // bytes (CRC16) stay in the delay line at eop.
    assign payload_byte_take = body_byte_valid & is_data_state;
    assign payload_push      = payload_byte_take & (pkt_byte_cnt >= 11'd3);

    // stuff_err in the PID byte: same cycle as the PID byte, or after it and before byte 2
    assign stuff_err_in_pid_byte = decode_cycle |
                                   ((state != S_EOP_WAIT) &
                                    (pkt_byte_cnt == 11'd1) & ~in_valid);

    // IGN masks the PHY flags.  rx_active is the final PHY status signal:
    // the PHY may present its final error indication in the cycle in which
    // rx_active falls.  in_active_d identifies that falling-edge cycle, so
    // capture the error before the FSM enters S_DONE.  No extra status-valid
    // interface signal is required; errors must not arrive after this cycle.
    assign in_ign_now  = decode_cycle ? (decoded_state == S_IGN) :
                         ((state == S_IGN) ||
                          ((state == S_EOP_WAIT) && (ended_in_state == S_IGN)));
    assign phy_flag_en = (in_active | in_eop | in_active_d) & ~in_ign_now;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pkt_pid          <= 4'd0;
            pkt_byte_cnt     <= 11'd0;
            payload_cnt      <= 11'd0;
            crc5             <= 5'h1F;
            crc16            <= 16'hFFFF;
            tok_byte1        <= 8'd0;
            tok_byte2_low    <= 3'd0;
            lat_pid_err      <= 1'b0;
            lat_stuff_err    <= 1'b0;
            lat_sync_err     <= 1'b0;
            lat_align_err    <= 1'b0;
            lat_line_err     <= 1'b0;
            lat_len_err      <= 1'b0;
            lat_stuff_in_pid <= 1'b0;
            lat_ovf_err      <= 1'b0;
            lat_abort        <= 1'b0;
            crc16_bad        <= 1'b0;
        end else begin
            //---------------- packet start
            if (decode_cycle) begin
                pkt_pid          <= in_byte[3:0];
                pkt_byte_cnt     <= 11'd1;
                payload_cnt      <= 11'd0;
                crc5             <= 5'h1F;
                crc16            <= 16'hFFFF;
                lat_pid_err      <= ~pid_check_ok;
                lat_len_err      <= 1'b0;
                lat_stuff_err    <= 1'b0;
                lat_sync_err     <= 1'b0;
                lat_align_err    <= 1'b0;
                lat_line_err     <= 1'b0;
                lat_stuff_in_pid <= 1'b0;
                lat_ovf_err      <= 1'b0;
                lat_abort        <= 1'b0;
                crc16_bad        <= 1'b0;
            end
            //---------------- one byte in a body state
            else if (body_byte_valid) begin
                if (pkt_byte_cnt != 11'h7FF) pkt_byte_cnt <= pkt_byte_cnt + 11'd1;
                case (state)
                    S_TOK_B1: begin                                // token / SOF byte 1
                        crc5      <= crc5_next;
                        tok_byte1 <= in_byte;
                    end
                    S_TOK_B2: begin                                // token / SOF byte 2
                        crc5          <= crc5_next;
                        tok_byte2_low <= in_byte[2:0];
                    end
                    S_TOK_END, S_HSHK: begin                       // extra byte: token > 3, handshake > 1
                        lat_len_err <= 1'b1;
                    end
                    S_DATA: begin                                  // data body
                        if (in_eop) crc16_bad <= crc16_chk_bad;    // EOP coincident with a body byte
                        if (payload_push) begin                    // oldest byte is payload
                            crc16 <= crc16_next;                   // payload only, CRC16 bytes are not fed
                            if (payload_cnt == 11'h7FF) lat_len_err <= 1'b1;   // counter would overflow
                            else                        payload_cnt <= payload_cnt + 11'd1;
                            if (~ctx_is_setup & ring_full) lat_ovf_err <= 1'b1;  // no room in the ring
                        end
                    end
                    default: ;
                endcase
            end
            //---------------- EOP: CRC16 is checked in this cycle, whether or not a byte is
            //                 valid concurrently. Re-seed the CRC engine after the check.
            if (in_eop) begin
                if (is_data_state && !body_byte_valid)
                    crc16_bad <= crc16_chk_bad;
                crc16 <= 16'hFFFF;
            end
            //---------------- PHY flags, latched in any state (set wins over the clear)
            if (phy_flag_en) begin
                if (in_stuff_err) begin
                    if (stuff_err_in_pid_byte) lat_stuff_in_pid <= 1'b1;
                    else                       lat_stuff_err    <= 1'b1;
                end
                if (in_sync_err)  lat_sync_err  <= 1'b1;
                if (in_align_err) lat_align_err <= 1'b1;
                if (in_line_err)  lat_line_err  <= 1'b1;
            end
            //---------------- abort: rx_active fell with no eop (ignored packets stay silent)
            if (pkt_abort && (state != S_IGN)) lat_abort <= 1'b1;


        end
    end

    // An error that already makes the packet unusable. Gates the payload write.
    //   hard: PID, sync, length, stuff-in-PID, ring overflow  - the packet is always dropped
    //   soft: PHY line error (line_err), bit-stuff, align (and CRC16, judged at eop)
    //         - the packet is dropped, except on isochronous endpoints, where it is
    //           still written and delivered (there is no retry)
    assign pkt_err_hard = lat_pid_err | lat_sync_err | lat_len_err | lat_stuff_in_pid | lat_ovf_err;
    assign pkt_err_soft = in_rx_err | in_line_err | lat_stuff_err | lat_align_err | lat_line_err;
    assign iso_rx       = ~ctx_is_setup & (ep_type == 2'b01);
    assign pkt_err_any  = pkt_err_hard | (pkt_err_soft & ~iso_rx);

    //--------------------------------------------------------------------------
    // Error calculation and packet verdict, evaluated in DONE on the whole packet
    //--------------------------------------------------------------------------
    assign verdict_done = (state == S_DONE);

    assign ended_tok_end = (ended_in_state == S_TOK_END);
    assign ended_sof     = ended_tok_end & (pkt_pid == PID_SOF);
    assign ended_token   = ended_tok_end & (pkt_pid != PID_SOF);
    assign ended_data    = (ended_in_state == S_DATA);
    assign ended_ack     = (ended_in_state == S_HSHK) & (pkt_pid == PID_ACK);
    assign ended_ignored = (ended_in_state == S_IGN);
    assign ended_short   = (ended_in_state == S_TOK_B1) || (ended_in_state == S_TOK_B2);  // eop before byte 3 (false or early eop)

    // The token address is checked against set_address in this block.
    // Endpoint, type and max-packet-size filtering remains with block 10 / the TX side.

    // stuff error in the PID byte: packet is ignored (Table 8-8); PID error has priority
    assign ign_stuff_in_pid = lat_stuff_in_pid & ~lat_pid_err;

    // length rules
    //   pkt_byte_cnt counts the PID, so a data packet needs at least 3 bytes (PID + CRC16)
    // qualified with verdict_done: ended_in_state is the previous packet's end state until the
    // new packet ends, while pkt_byte_cnt restarts at the new packet's PID. Outside DONE the two
    // disagree and would give a one-clock false pulse.
    // PID is included in pkt_byte_cnt; a DATA packet needs at least PID + 2 CRC bytes.
    assign data_too_short = verdict_done & ended_data & (pkt_byte_cnt < 11'd3);
    assign setup_len_bad  = ended_data & ctx_is_setup & (payload_cnt != 11'd8);   // SETUP data is exactly 8 bytes

    // maximum payload per speed (CRC16 not counted); the real per-endpoint max packet size is
    // checked by block 10.   low speed: 8   full speed: 1023   high / eUSB2V2: 1024
    assign payload_len_max = speed_is_ls ? 11'd8 : (speed == 2'b01) ? 11'd1023 : 11'd1024;
    // per-type limit: a data packet larger than the max packet size of its transfer type
    // and speed is a length error (dropped, no handshake). speed[1] covers high speed and
    // eUSB2V2. SETUP data is checked separately (exactly 8 bytes).
    always_comb begin
        case (ep_type)
            2'b00:   type_mps = speed_is_ls ? CTRL_MPS_LS : speed_is_hs ? CTRL_MPS_HS : CTRL_MPS_FS;
            2'b01:   type_mps = speed_is_hs ? ISO_MPS_HS  : ISO_MPS_FS;
            2'b10:   type_mps = speed_is_hs ? BULK_MPS_HS : BULK_MPS_FS;
            default: type_mps = speed_is_ls ? INT_MPS_LS  : speed_is_hs ? INT_MPS_HS : INT_MPS_FS;
        endcase
    end
    assign data_too_long = ended_data & ((payload_cnt > payload_len_max) |
                                         (~ctx_is_setup & (payload_cnt > type_mps)));

    // buffer room: a good packet that needs a descriptor and finds the FIFO full is dropped
    assign flag_ovf = verdict_done & desc_full & (ended_token | ended_data | ended_ack);

    // the eight flags: 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop
    // ("ignored" is not a flag bit: it is reported by rx_pkt_ign alone)
    //
    // False eop (bit 7): the packet ended before it could be complete - a token / SOF with
    // fewer than 3 bytes, or a data packet shorter than PID + CRC16. The structure alone
    // proves the eop was early. It always comes together with the len flag (bit 5) and
    // rx_pkt_err. A false eop inside a long data packet cannot be told from a corrupted
    // packet; it is reported by crc16 / len / align as before.
    // A packet that is ignored (stuff error in PID) never reports it.
    assign flag_sync  = lat_sync_err;
    assign flag_pid   = lat_pid_err;
    assign flag_crc5  = ended_tok_end & (crc5 != 5'b01100);
    assign flag_crc16 = ended_data & ~data_too_short & crc16_bad;
    assign flag_stuff = lat_stuff_err;
    assign flag_len   = lat_len_err | ended_short | data_too_short | setup_len_bad |
                        data_too_long | lat_ovf_err | flag_ovf | lat_abort;
    assign flag_align = lat_align_err;
    // line_err: own flag bit. Latched during the packet; a line_err seen in the DONE cycle
    // (not the next packet's decode cycle) still belongs to this packet.
    assign flag_line  = lat_line_err | (in_line_err & ~decode_cycle);
    assign flag_ign   = ended_ignored | ign_stuff_in_pid;   // internal: selects rx_pkt_ign
    assign flag_false_eop = verdict_done & (ended_short | data_too_short) & ~ign_stuff_in_pid;

    // PHY error line (rx_err) with no individual flag set: still an error, report it as align
    // (the PHY reports a partial byte or line fault, a false eop often lands here).
    // ~decode_cycle: when the next packet's PID byte is decoded in this very DONE cycle,
    // in_rx_err belongs to that new packet and must not hit this verdict.
    assign err_flags_comb = {ign_stuff_in_pid ? 1'b0 : flag_line,                  // 8 line
                             flag_false_eop,                                       // 7 false eop
                             ign_stuff_in_pid ? 7'b0 :
                                 {flag_align | (in_rx_err & ~decode_cycle &
                                                ~(lat_sync_err | lat_stuff_err | lat_align_err)),
                                  flag_len, flag_stuff, flag_crc16, flag_crc5, flag_pid, flag_sync}};

    // bit 7 (false eop) always comes with len, so it is left out of the error OR
    // Compare only after the device address register has been programmed.
    assign flag_addr_mismatch = verdict_done & ended_token & set_addr_valid &
                                (tok_byte1[6:0] != set_address);
    // Endpoint check. Judged only on an otherwise good token / data packet for this
    // device, so the endpoint number can be trusted. Not for SOF or ACK.
    assign flag_ep_err = verdict_done & (ended_token | ended_data) & ~flag_ign &
                         ~(|{err_flags_comb[8], err_flags_comb[6:0]}) & ~flag_addr_mismatch &
                         ~endpoint_enable[info_ep];
    assign verdict_err       = verdict_done & ((|{err_flags_comb[8], err_flags_comb[6:0]}) |
                                               flag_addr_mismatch | flag_ep_err);
    assign verdict_ign       = verdict_done & ~verdict_err & flag_ign;
    assign verdict_good      = verdict_done & ~verdict_err & ~verdict_ign;

    assign verdict_pkt_valid = verdict_good & (ended_token | ended_data | ended_ack);   // not for SOF
    assign verdict_sof_valid = verdict_good & ended_sof;

    // Data toggle check (USB 2.0 section 8.6). A repeat of an accepted packet (the
    // host missed our ACK) is discarded, but must still be ACKed. PID[3] is the toggle.
    assign dup_drop      = verdict_pkt_valid & ended_data & ~ctx_is_setup &
                           ~iso_rx & (pkt_pid[3] != exp_toggle[info_ep]);

    // No space: discard the data. This is not a packet error (tx_err stays low and
    // tx_pid_valid still pulses, so the TX side can answer NAK). SETUP is exempt.
    assign space_drop    = verdict_pkt_valid & ended_data & ~ctx_is_setup &
                           ~ep_space_available & ~dup_drop;
    // Isochronous data with only CRC16 [3], stuff [4], align [6] or line [8] errors is
    // delivered anyway. tx_err and rx_err_flags still report it. Sync, PID, CRC5,
    // length / overflow and false EOP errors always drop the packet.
    assign iso_bad_deliver = verdict_err & ended_data & iso_rx & ~flag_ign &
                             ~(|{err_flags_comb[7], err_flags_comb[5], err_flags_comb[2:0]}) &
                             endpoint_enable[info_ep] & ep_space_available;
    assign pkt_deliver     = (verdict_pkt_valid & ~space_drop & ~dup_drop) | iso_bad_deliver;

    // commands for usb2_rx_buffer
    assign pkt_drop     = pkt_abort | (verdict_err & ~iso_bad_deliver) | verdict_ign | space_drop | dup_drop;
    assign data_commit  = pkt_deliver & ended_data & ~ctx_is_setup;
    assign setup_start  = verdict_pkt_valid & ended_data &  ctx_is_setup;

    // Expected toggle: SETUP forces DATA1, each accepted packet flips it,
    // and a disabled endpoint goes back to DATA0.
    always_comb begin
        exp_toggle_next = exp_toggle;
        if (setup_start)      exp_toggle_next[info_ep] = 1'b1;
        else if (data_commit) exp_toggle_next[info_ep] = ~exp_toggle[info_ep];
        exp_toggle_next = exp_toggle_next & endpoint_enable;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) exp_toggle <= 16'd0;
        else        exp_toggle <= exp_toggle_next;
    end

    // descriptor content: a data packet takes address / endpoint / type from the token context
    assign info_pid      = pkt_pid;
    assign info_ep       = ended_data ? ctx_ep   : {tok_byte2_low, tok_byte1[7]};
    assign info_is_data  = ended_data;
    assign info_is_setup = ended_data & ctx_is_setup;
    assign info_len      = payload_cnt;

    //--------------------------------------------------------------------------
    // Token context: set by an accepted OUT or SETUP; at speed 11 a good MDATA sets it again
    //--------------------------------------------------------------------------
    assign token_ctx_set = verdict_pkt_valid & ended_token & ((pkt_pid == PID_OUT) | (pkt_pid == PID_SETUP));
    assign mdata_ctx_set = verdict_pkt_valid & ended_data & speed_is_hsx & (pkt_pid == PID_MDATA);
    assign ctx_set_now   = token_ctx_set | mdata_ctx_set;
    assign ctx_set_setup = token_ctx_set & (pkt_pid == PID_SETUP);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctx_valid    <= 1'b0;
            ctx_is_setup <= 1'b0;
            ctx_ep       <= 4'd0;
        end else begin
            if (data_timeout) ctx_valid <= 1'b0;
            if (ctx_set_now)  ctx_valid <= 1'b1;
            if (token_ctx_set) begin
                ctx_is_setup <= (pkt_pid == PID_SETUP);
                ctx_ep       <= {tok_byte2_low, tok_byte1[7]};
            end
            if (decode_cycle) ctx_valid <= 1'b0;      // single use: every sop consumes it
        end
    end

    //--------------------------------------------------------------------------
    // Handshake information for the TX side.
    //
    // Token/data verdicts retain the normal S_DONE timing. A Host ACK is a
    // one-byte handshake, so its packet-level checks are complete as soon as
    // rx_active falls after the final PHY status cycle. Accept that ACK in
    // S_EOP_WAIT on the rx_active-low cycle rather than waiting for S_DONE.
    //
    // Keep verdict_done unchanged: changing it would move token/data/SOF and
    // buffer descriptor timing as well. ack_early_seen suppresses the normal
    // S_DONE ACK path after an early acceptance, preventing a 2-cycle tx_ack.
    //--------------------------------------------------------------------------
    assign tx_pid_valid = verdict_done;          // every packet that reaches S_DONE, good or bad
    assign tx_pkt_good  = verdict_pkt_valid & (ended_token | ended_data);

    assign ack_eop_complete = (state == S_EOP_WAIT) & ~in_active;

    // Match the error/ignore conditions that can invalidate an ACK in the
    // normal verdict path. ACK has no CRC5/CRC16 check. desc_full is included
    // because flag_ovf rejects an ACK when its descriptor cannot be queued.
    // Raw PHY indications are included combinationally on the rx_active-fall
    // cycle; the same indications are also latched by phy_flag_en above for
    // the normal S_DONE verdict used by token and DATA packets.
    assign ack_early_error = lat_sync_err | lat_pid_err | lat_len_err |
                             lat_stuff_err | lat_stuff_in_pid | lat_align_err |
                             lat_line_err | lat_ovf_err | desc_full |
                             in_rx_err | in_line_err;

    assign ack_early_accept = ack_eop_complete & ended_ack & ~ack_early_error;

    // Suppress the later S_DONE indication if this ACK was already accepted
    // in S_EOP_WAIT. Clear the suppression bit after the S_DONE cycle.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_early_seen <= 1'b0;
        end else if (ack_early_accept) begin
            ack_early_seen <= 1'b1;
        end else if ((state == S_DONE) || decode_cycle) begin
            ack_early_seen <= 1'b0;
        end
    end

    // tx_ack reports a HOST->DEVICE ACK reception, not a device ACK request.
    assign host_ack_accept = ack_early_accept |
                             (verdict_pkt_valid & ended_ack & ~ack_early_seen);
    assign tx_ack = host_ack_accept;

    // CHANGE: tx_err is now a state decode. S_ERROR is entered one clock after every
    // S_DONE (unless a new sop was decoded in the S_DONE cycle), so tx_err is a
    // one-cycle pulse. rx_err_flags is already valid in S_DONE and still the same in
    // S_ERROR, and says whether the packet was actually bad.
    assign tx_err = (state == S_ERROR);

    //--------------------------------------------------------------------------
    // Error outputs. rx_err_flags holds the SAME value in S_DONE and in the
    // cycle after it (S_ERROR, or the first cycle of a back-to-back packet):
    //   - err_flags_now : the flags of the packet, evaluated in S_DONE
    //   - err_flags_q   : err_flags_now registered, so it repeats one cycle later
    //   - rx_err_flags  : err_flags_now while in S_DONE, err_flags_q afterwards
    // tx_pid_valid (S_DONE) and tx_err (S_ERROR) therefore both see valid flags.
    //   - rx_err_flags[10] is set for a token address mismatch against set_address.
    //   - rx_err_flags[9] (timeout_err) is set only when the DATA-after-OUT/SETUP
    //     turn-around timer expires. There is no Host-ACK response timeout here.
    //     It gives no tx_err pulse: there is no packet to judge. It is a one-cycle
    //     pulse that appears one clock after the timeout.
    //--------------------------------------------------------------------------
    logic [11:0] err_flags_now, err_flags_q;

    always_comb begin
        err_flags_now = 12'd0;
        if (timeout_err)                                   err_flags_now[9]   = 1'b1;
        if (verdict_err)                                   err_flags_now[8:0] = err_flags_comb;
        if (verdict_done && ended_token && set_addr_valid) err_flags_now[10]  = (tok_byte1[6:0] != set_address);
        if (flag_ep_err)                                   err_flags_now[11]  = 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) err_flags_q <= 12'd0;
        else        err_flags_q <= err_flags_now;
    end

    assign rx_err_flags = verdict_done ? err_flags_now : err_flags_q;

    //--------------------------------------------------------------------------
    // SOF outputs
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sof_valid <= 1'b0;
        end else begin
            rx_sof_valid <= verdict_sof_valid;
        end
    end

    //--------------------------------------------------------------------------
    // Host response tracking
    //   - A good ACK is taken whenever it arrives (tx_ack) and remembered in ack_rcvd.
    //   - A good IN token starts a new transaction: ack_rcvd is cleared.
    //   - rsp_expected (end of the host-response window) with no good ACK received
    //     for this transaction sets the internal rsp_timeout status.
    //     A good ACK in the same cycle as rsp_expected still wins.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_rcvd    <= 1'b0;
            rsp_timeout <= 1'b0;
        end else begin
            rsp_timeout <= rsp_expected & ~ack_rcvd & ~host_ack_accept;
            if (rsp_expected)                                                  ack_rcvd <= 1'b0;
            if (verdict_pkt_valid & ended_token & (pkt_pid == PID_IN))         ack_rcvd <= 1'b0;
            if (host_ack_accept)                                               ack_rcvd <= 1'b1;
        end
    end

    //--------------------------------------------------------------------------
    // DATA-after-token turn-around timer (USB 2.0 Section 8.7.2).
    // data_wait is armed from the token verdict in DONE, one clk after token EOP;
    // preload data_cnt=1 below to account for that internal verdict pipeline cycle.
    // Host ACK / response timeout are handled separately.
    //--------------------------------------------------------------------------
    assign turnaround_limit = (speed == 2'b00) ? 11'(LIM_LS) :
                              (speed == 2'b01) ? 11'(LIM_FS) :
                              (speed == 2'b10) ? 11'(LIM_HS) : 11'(LIM_HSX);

    assign data_timeout = data_wait & (data_cnt >= turnaround_limit);
    assign rx_data_tmo = data_timeout & ~decode_cycle;
    assign timeout_err = rx_data_tmo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_wait        <= 1'b0;
            data_cnt         <= 11'd0;
        end else begin
            // data wait: starts at the verdict of an accepted OUT/SETUP (or MDATA at speed 11)
            if (ctx_set_now) begin
                data_wait <= 1'b1;
                data_cnt  <= 11'd1; // compensate DONE/verdict being one clk after token EOP
            end else if (data_timeout) begin
                data_wait <= 1'b0;
            end else if (data_wait) begin
                data_cnt  <= data_cnt + 11'd1;
            end
            // DATA-after-OUT/SETUP turnaround timer ends when the next packet
            // begins. This timer is unrelated to the IN response context.
            if (decode_cycle) begin
                data_wait <= 1'b0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Simulation-only debug: data toggle verdict for every data packet.
    // Not synthesized. Remove once the duplicate-DATA0 issue is closed.
    //--------------------------------------------------------------------------
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (verdict_done & ended_data)
            $display("%0t DATA verdict: pid=%b info_ep=%0d exp_tog=%b ep_type=%b iso_rx=%b setup=%b dup_drop=%b",
                     $time, pkt_pid, info_ep, exp_toggle[info_ep], ep_type, iso_rx, ctx_is_setup, dup_drop);
    end
    // synthesis translate_on

endmodule

//updated for all transfers
