//==============================================================================
// usb2_rx_fsm_err.sv
//
// USB 2.0 / eUSB2V2 device RX protocol layer - module 1 of 3
//   FSM + error calculation:
//     byte intake, PID check, receive FSM, per-packet datapath (CRC5, CRC16,
//     length counters), error latches, packet verdict, token context,
//     turn-around timers, error / handshake outputs.
//
// It does NOT store any payload. It tells usb2_rx_buffer what to do:
//     payload_push / payload_byte_take   a payload byte is leaving the delay line
//     pkt_drop                           roll the payload ring back
//     data_commit / setup_start          keep the payload / start SETUP stream
//     pkt_deliver + info_*               queue one descriptor (good packet)
// and it reads ring_full / desc_full back from usb2_rx_buffer.
//
// Conventions
//   - One byte per clock from the PHY (60 MHz). One async active-low reset.
//   - "DONE" = the FSM cycle after eop. tx_* outputs and the verdict are valid
//     in DONE. Error pulses appear one cycle later.
//==============================================================================
/*module usb2_rx_fsm_err #(
    parameter int LIM_LS  = 1320,  // turn-around limits, eop to sop, in clk cycles (60 MHz)
    parameter int LIM_FS  = 165,
    parameter int LIM_HS  = 102,
    parameter int LIM_HSX = 60     // speed = 11 (eUSB2V2), TTIMEOUT = 1 us
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic        rsp_expected,    // TX side: end of own IN data packet, ACK expected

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
    output logic [7:0]  in_byte,             // registered PHY byte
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
    output logic [6:0]  info_addr,
    output logic [3:0]  info_ep,
    output logic        info_is_data,
    output logic        info_is_setup,
    output logic [10:0] info_len,

    // ---- to TX side (valid in the DONE cycle)
    output logic        bt_pid_valid,        // 1 clk, one cycle after rx_byte (PID byte): PID check good
    output logic        tx_pid_valid,
    output logic        tx_ack,
    output logic        tx_err,

    // ---- error reporting
    output logic [9:0]  rx_err_flags,        // 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop, 8 line, 9 timeout

    // ---- SOF
    output logic        rx_sof_valid
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam logic [4:0] S_IDLE    = 5'd0,
                           S_OUT     = 5'd1,
                           S_IN      = 5'd2,
                           S_SETUP   = 5'd3,
                           S_PING    = 5'd4,
                           S_SOF     = 5'd5,
                           S_TOK_B2  = 5'd6,
                           S_SOF_B2  = 5'd7,
                           S_TOK_END = 5'd8,
                           S_DATA0   = 5'd9,
                           S_DATA1   = 5'd10,
                           S_DATA2   = 5'd11,
                           S_MDATA   = 5'd12,
                           S_ACK     = 5'd13,
                           S_IGN     = 5'd14,
                           S_PID_ERR = 5'd15,
                           S_DONE    = 5'd16,
                           S_ERROR   = 5'd17;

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

    // registered PHY inputs ("in_*")
    logic        in_sop, in_eop, in_active, in_active_d, in_valid;
    logic        in_stuff_err, in_sync_err, in_align_err, in_line_err, in_rx_err;
    logic        eop_seen;
    logic        pkt_abort;

    // FSM
    logic [4:0]  state, state_next, ended_in_state;
    logic        in_body_state, decode_cycle;
    logic [4:0]  decoded_state;
    logic [4:0]  state_after_byte;       // state this body byte moves the FSM to (eop on last byte)

    // per-packet registers
    logic [3:0]  pkt_pid;
    logic [10:0] pkt_byte_cnt;           // counts the PID too, saturates at 2047
    logic [4:0]  crc5, crc5_next;
    logic [15:0] crc16, crc16_next;
    logic [7:0]  tok_byte1;              // token byte 1: {ENDP[0], ADDR[6:0]} / frame[7:0]
    logic [2:0]  tok_byte2_low;          // token byte 2 [2:0]: ENDP[3:1] / frame[10:8]

    // error latches
    logic        lat_pid_err, lat_stuff_err, lat_sync_err, lat_align_err;
    logic        lat_len_err, lat_stuff_in_pid, lat_ovf_err, lat_line_err;

    // token context
    logic        ctx_valid;
    logic [3:0]  ctx_ep;
    logic [6:0]  ctx_addr;
    logic        ctx_set_now, ctx_set_setup;
    logic        ctx_valid_eff, ctx_setup_eff;

    // timers
    logic        data_wait, ack_wait;
    logic [10:0] data_cnt, ack_cnt;
    logic [10:0] turnaround_limit;
    logic        data_timeout, ack_timeout;
    logic        rx_data_tmo, rx_ack_tmo;      // internal timeout pulses (no longer ports)
    logic        timeout_err;                  // either timeout: rx_err_flags[9]

    // verdict
    logic        ended_tok_end, ended_sof, ended_token, ended_data, ended_ack, ended_ignored, ended_short;
    logic        ign_stuff_in_pid;
    logic        flag_sync, flag_pid, flag_crc5, flag_crc16, flag_stuff, flag_len, flag_align, flag_line, flag_ign;
    logic        flag_false_eop;
    logic        flag_ovf;
    logic        data_too_short, setup_len_bad, data_too_long;
    logic [10:0] payload_len_max;
    logic [8:0]  err_flags_comb;         // combinational packet flags (bits 0..8), registered into rx_err_flags
    logic        verdict_err, verdict_ign, verdict_good, verdict_sof_valid, verdict_pkt_valid;
    logic        pkt_err_hard, pkt_err_soft;
    logic        token_ctx_set, mdata_ctx_set;

    // misc
    logic        speed_is_ls, speed_is_hs, speed_is_hsx;
    logic        body_byte_valid, is_data_state;
    logic        pid_check_ok;
    logic        pid_ok_raw, body_next, decode_early;
    logic        phy_flag_en, in_ign_now, stuff_err_in_pid_byte;

    assign speed_is_ls  = (speed == 2'b00);
    assign speed_is_hs  = speed[1];
    assign speed_is_hsx = (speed == 2'b11);
   //logic        rx_err;

    //--------------------------------------------------------------------------
    // Byte intake and framing: everything downstream works on the registered in_* bus
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            in_sop       <= 1'b0;
            in_eop       <= 1'b0;
            in_active    <= 1'b0;
            in_active_d  <= 1'b0;
            in_valid     <= 1'b0;
            in_byte      <= 8'd0;
            in_stuff_err <= 1'b0;
            in_sync_err  <= 1'b0;
            in_align_err <= 1'b0;
            in_line_err  <= 1'b0;
            in_rx_err    <= 1'b0;
            eop_seen     <= 1'b0;
        end else begin
            in_sop       <= sop;
            in_eop       <= eop;
            in_active    <= rx_active;
            in_active_d  <= in_active;
            in_valid     <= rx_byte_valid & rx_active;
            in_byte      <= rx_byte;
            in_stuff_err <= stuff_err;
            in_sync_err  <= sync_err;
            in_align_err <= align_err;
            in_line_err  <= line_err;
            in_rx_err    <= stuff_err | sync_err | align_err;
            if (in_sop)      eop_seen <= 1'b0;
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

    // PID check on the raw rx_byte (cycle 0), result registered: bt_pid_valid pulses
    // one clock after rx_byte. The FSM state seen by the decode cycle (cycle 1) is
    // state_next of cycle 0, so decode_early is exactly decode_cycle one clock ahead.
    assign pid_ok_raw   = (rx_byte[7:4] == ~rx_byte[3:0]) && (rx_byte[3:0] != 4'b0000);
    assign body_next    = (state_next != S_IDLE) && (state_next != S_DONE) && (state_next != S_ERROR);
    assign decode_early = sop & rx_byte_valid & rx_active & ~body_next;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) bt_pid_valid <= 1'b0;
        else        bt_pid_valid <= decode_early & pid_ok_raw;
    end

    //--------------------------------------------------------------------------
    // Receive FSM
    //--------------------------------------------------------------------------
    assign in_body_state = (state != S_IDLE) && (state != S_DONE) && (state != S_ERROR);

    // A sop in IDLE, DONE or ERROR is decoded in that cycle (section 5.8.5)
    assign decode_cycle = in_sop & in_valid & ~in_body_state;

    // context as seen by the decode cycle: a token accepted in this very DONE cycle counts
    assign ctx_valid_eff = ctx_valid | ctx_set_now;
    assign ctx_setup_eff = ctx_set_now ? ctx_set_setup   : ctx_is_setup;

    // PID decode, section 5.8.2. The PID group (PID[1:0]) decides the packet format:
    // 01 token (3 bytes), 10 handshake (1 byte), 11 data (variable), 00 special.
    always_comb begin
        if (!pid_check_ok) begin
            decoded_state = S_PID_ERR;
        end else begin
            case (in_byte[3:0])
                PID_OUT:   decoded_state = S_OUT;
                PID_IN:    decoded_state = S_IN;
                PID_SETUP: decoded_state = S_SETUP;
                PID_PING:  decoded_state = speed_is_hs ? S_PING : S_IGN;
                PID_SOF:   decoded_state = speed_is_ls ? S_IGN  : S_SOF;
                PID_DATA0: decoded_state = ctx_valid_eff                                  ? S_DATA0 : S_IGN;
                PID_DATA1: decoded_state = (ctx_valid_eff & ~ctx_setup_eff)               ? S_DATA1 : S_IGN;
                PID_DATA2: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA2 : S_IGN;
                PID_MDATA: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_MDATA : S_IGN;
                PID_ACK:   decoded_state = ack_wait ? S_ACK : S_IGN;
                default:   decoded_state = S_IGN;   // NAK, STALL, NYET, PRE/ERR, SPLIT
            endcase
        end
    end

    // State the FSM reaches once the byte being received in this cycle is consumed.
    // Used when eop arrives together with the last byte of the packet.
    always_comb begin
        case (state)
            S_OUT, S_IN, S_SETUP, S_PING: state_after_byte = S_TOK_B2;
            S_SOF:                        state_after_byte = S_SOF_B2;
            S_TOK_B2, S_SOF_B2:           state_after_byte = S_TOK_END;
            default:                      state_after_byte = state;
        endcase
    end

    // next state
    always_comb begin
        state_next = state;
        case (state)
            S_IDLE: begin
                if (decode_cycle) state_next = decoded_state;
            end
            S_DONE: begin
                state_next = verdict_err ? S_ERROR : S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            S_ERROR: begin
                state_next = S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            default: begin                      // every body state
                if (pkt_abort)      state_next = S_IDLE;
                else if (in_eop)    state_next = S_DONE;
                else if (in_valid) begin
                    case (state)
                        S_OUT, S_IN, S_SETUP, S_PING: state_next = S_TOK_B2;
                        S_SOF:                        state_next = S_SOF_B2;
                        S_TOK_B2, S_SOF_B2:           state_next = S_TOK_END;
                        default:                      state_next = state;
                    endcase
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
            // which body state ended; if eop comes with the last byte, that byte counts
            if (in_body_state && in_eop && !pkt_abort) begin
                ended_in_state <= in_valid ? state_after_byte : state;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-packet datapath
    //   - pkt_byte_cnt counts the PID too and saturates at 2047
    //   - CRC engines are seeded at the decode cycle; the PID is never included
    //   - token fields are held in shadow registers and used only after the CRC5 check
    //--------------------------------------------------------------------------
    assign body_byte_valid = in_valid & in_body_state;
    assign is_data_state   = (state >= S_DATA0) && (state <= S_MDATA);

    // CRC5: x^5 + x^2 + 1, bits fed LSB first. CRC16: x^16 + x^15 + x^2 + 1.
    always_comb begin
        crc5_next  = crc5;
        crc16_next = crc16;
        for (int i = 0; i < 8; i++) begin
            crc5_next  = {crc5_next[3:0], 1'b0}   ^ ((crc5_next[4]   ^ in_byte[i]) ? 5'b00101   : 5'b00000);
            crc16_next = {crc16_next[14:0], 1'b0} ^ ((crc16_next[15] ^ in_byte[i]) ? 16'h8005   : 16'h0000);
        end
    end

    // Delay-line control for usb2_rx_buffer: once PID + 2 bytes have arrived, every
    // new byte pushes the oldest held byte out. That byte is payload; the last two
    // bytes (CRC16) stay in the delay line at eop.
    assign payload_byte_take = body_byte_valid & is_data_state;
    assign payload_push      = payload_byte_take & (pkt_byte_cnt >= 11'd3);

    // stuff_err in the PID byte: same cycle as the PID byte, or after it and before byte 2
    assign stuff_err_in_pid_byte = decode_cycle | ((pkt_byte_cnt == 11'd1) & ~in_valid);

    // IGN masks the PHY flags
    assign in_ign_now  = decode_cycle ? (decoded_state == S_IGN) : (state == S_IGN);
    assign phy_flag_en = (in_active | in_eop) & ~in_ign_now;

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
            end
            //---------------- one byte in a body state
            else if (body_byte_valid) begin
                if (pkt_byte_cnt != 11'h7FF) pkt_byte_cnt <= pkt_byte_cnt + 11'd1;
                case (state)
                    S_OUT, S_IN, S_SETUP, S_PING, S_SOF: begin     // token byte 1
                        crc5      <= crc5_next;
                        tok_byte1 <= in_byte;
                    end
                    S_TOK_B2, S_SOF_B2: begin                      // token byte 2
                        crc5          <= crc5_next;
                        tok_byte2_low <= in_byte[2:0];
                    end
                    S_TOK_END, S_ACK: begin                        // extra byte: token > 3, handshake > 1
                        lat_len_err <= 1'b1;
                    end
                    S_DATA0, S_DATA1, S_DATA2, S_MDATA: begin
                        crc16 <= crc16_next;                       // payload and CRC16 both go through
                        if (payload_push) begin                    // oldest byte is payload
                            if (payload_cnt == 11'h7FF) lat_len_err <= 1'b1;   // counter would overflow
                            else                        payload_cnt <= payload_cnt + 11'd1;
                            if (~ctx_is_setup & ring_full) lat_ovf_err <= 1'b1;  // no room in the ring
                        end
                    end
                    default: ;
                endcase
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


        end
    end

    // An error that already makes the packet unusable. Gates the payload write.
    //   hard: PID, sync, length, stuff-in-PID, ring overflow  - the packet is always dropped
    //   soft: PHY line error (line_err), bit-stuff, align (and CRC16, judged at eop)
    //         - the packet is dropped (the receiver is endpoint-type agnostic: no isochronous exception)
    assign pkt_err_hard = lat_pid_err | lat_sync_err | lat_len_err | lat_stuff_in_pid | lat_ovf_err;
    assign pkt_err_soft = in_rx_err | in_line_err | lat_stuff_err | lat_align_err | lat_line_err;
    assign pkt_err_any  = pkt_err_hard | pkt_err_soft;

    //--------------------------------------------------------------------------
    // Error calculation and packet verdict, evaluated in DONE on the whole packet
    //--------------------------------------------------------------------------
    assign verdict_done = (state == S_DONE);

    assign ended_tok_end = (ended_in_state == S_TOK_END);
    assign ended_sof     = ended_tok_end & (pkt_pid == PID_SOF);
    assign ended_token   = ended_tok_end & (pkt_pid != PID_SOF);
    assign ended_data    = (ended_in_state >= S_DATA0) && (ended_in_state <= S_MDATA);
    assign ended_ack     = (ended_in_state == S_ACK);
    assign ended_ignored = (ended_in_state == S_IGN);
    assign ended_short   = (ended_in_state >= S_OUT) && (ended_in_state <= S_SOF_B2);  // eop before byte 3 (false or early eop)

    // No endpoint table / endpoint type in this block: every well-formed token is accepted.
    // Address, endpoint, type and max-packet-size filtering is done by block 10 / the TX side.

    // stuff error in the PID byte: packet is ignored (Table 8-8); PID error has priority
    assign ign_stuff_in_pid = lat_stuff_in_pid & ~lat_pid_err;

    // length rules
    //   pkt_byte_cnt counts the PID, so a data packet needs at least 3 bytes (PID + CRC16)
    // qualified with verdict_done: ended_in_state is the previous packet's end state until the
    // new packet ends, while pkt_byte_cnt restarts at the new packet's PID. Outside DONE the two
    // disagree and would give a one-clock false pulse.
    assign data_too_short = verdict_done & ended_data & (pkt_byte_cnt < 11'd2);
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
    assign flag_crc16 = ended_data & ~data_too_short & (crc16 != 16'h800D);
    assign flag_stuff = lat_stuff_err;
    assign flag_len   = lat_len_err | ended_short | data_too_short | setup_len_bad |
                        data_too_long | lat_ovf_err | flag_ovf;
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
    assign verdict_err       = verdict_done & (|{err_flags_comb[8], err_flags_comb[6:0]});
    assign verdict_ign       = verdict_done & ~verdict_err & flag_ign;
    assign verdict_good      = verdict_done & ~verdict_err & ~verdict_ign;

    assign verdict_pkt_valid = verdict_good & (ended_token | ended_data | ended_ack);   // not for SOF
    assign verdict_sof_valid = verdict_good & ended_sof;

    assign pkt_deliver   = verdict_pkt_valid;

    // commands for usb2_rx_buffer
    assign pkt_drop     = pkt_abort | verdict_err | verdict_ign;
    assign data_commit  = pkt_deliver & ended_data & ~ctx_is_setup;
    assign setup_start  = verdict_pkt_valid & ended_data &  ctx_is_setup;

    // descriptor content: a data packet takes address / endpoint / type from the token context
    assign info_pid      = pkt_pid;
    assign info_addr     = ended_data ? ctx_addr : tok_byte1[6:0];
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
            ctx_addr     <= 7'd0;
        end else begin
            if (data_timeout) ctx_valid <= 1'b0;
            if (ctx_set_now)  ctx_valid <= 1'b1;
            if (token_ctx_set) begin
                ctx_is_setup <= (pkt_pid == PID_SETUP);
                ctx_ep       <= {tok_byte2_low, tok_byte1[7]};
                ctx_addr     <= tok_byte1[6:0];
            end
            if (decode_cycle) ctx_valid <= 1'b0;      // single use: every sop consumes it
        end
    end

    //--------------------------------------------------------------------------
    // Handshake information for the TX side: combinational, valid in DONE.
    //--------------------------------------------------------------------------
    assign tx_pid_valid = verdict_pkt_valid & (ended_token | ended_data);
    assign tx_ack       = verdict_pkt_valid & ended_ack;
    assign tx_err       = verdict_err;                                             // only tx_err for an errored packet

    //--------------------------------------------------------------------------
    // Error outputs. All registered together, so the pulses and the flags line
    // up (one cycle after DONE, also when a sop replaced ERROR).
    //   - rx_err_flags is loaded on an error and held until the next
    //     sop clears it. A load in the same cycle as the clear wins.
    //   - rx_err_flags[9] (timeout_err) is set when a turn-around timer expires (data after
    //     OUT/SETUP, or host ACK). It is OR-ed in, held until the next sop, and gives
    //     no rx_pkt_err pulse: there is no packet to judge.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_err_flags <= 10'd0;
        end else begin
            if (decode_cycle)                 rx_err_flags <= 10'd0;
            if (timeout_err)                  rx_err_flags[9]   <= 1'b1;
            if (verdict_err)                  rx_err_flags[8:0] <= err_flags_comb;   // an ignored packet has no flags
        end
    end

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
    // Turn-around timers (eop to sop, in clk cycles)
    //--------------------------------------------------------------------------
    assign turnaround_limit = (speed == 2'b00) ? 11'(LIM_LS) :
                              (speed == 2'b01) ? 11'(LIM_FS) :
                              (speed == 2'b10) ? 11'(LIM_HS) : 11'(LIM_HSX);

    assign data_timeout = data_wait & (data_cnt >= turnaround_limit);
    assign ack_timeout  = ack_wait  & (ack_cnt  >= turnaround_limit);

    // The wait flag clears in the cycle after the limit is reached, so each
    // timeout is a one clock pulse. A sop in the same cycle cancels the wait,
    // but the pulse is still seen for that cycle only if the limit was reached.
    assign rx_data_tmo = data_timeout & ~decode_cycle;
    assign rx_ack_tmo  = ack_timeout  & ~decode_cycle;
    assign timeout_err = rx_data_tmo | rx_ack_tmo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_wait <= 1'b0;
            data_cnt  <= 11'd0;
            ack_wait  <= 1'b0;
            ack_cnt   <= 11'd0;
        end else begin
            // data wait: starts at the verdict of an accepted OUT/SETUP (or MDATA at speed 11)
            if (ctx_set_now) begin
                data_wait <= 1'b1;
                data_cnt  <= 11'd0;
            end else if (data_timeout) begin
                data_wait <= 1'b0;
            end else if (data_wait) begin
                data_cnt  <= data_cnt + 11'd1;
            end
            // ack wait: starts at rsp_expected
            if (rsp_expected) begin
                ack_wait <= 1'b1;
                ack_cnt  <= 11'd0;
            end else if (ack_timeout) begin
                ack_wait <= 1'b0;
            end else if (ack_wait) begin
                ack_cnt  <= ack_cnt + 11'd1;
            end
            // both stop at the next sop
            if (decode_cycle) begin
                data_wait <= 1'b0;
                ack_wait  <= 1'b0;
            end
        end
    end

endmodule*/


//==============================================================================
// usb2_rx_fsm_err.sv
//
// USB 2.0 / eUSB2V2 device RX protocol layer - module 1 of 3
//   FSM + error calculation:
//     byte intake, PID check, receive FSM, per-packet datapath (CRC5, CRC16,
//     length counters), error latches, packet verdict, token context,
//     turn-around timers, error / handshake outputs.
//
// It does NOT store any payload. It tells usb2_rx_buffer what to do:
//     payload_push / payload_byte_take   a payload byte is leaving the delay line
//     pkt_drop                           roll the payload ring back
//     data_commit / setup_start          keep the payload / start SETUP stream
//     pkt_deliver + info_*               queue one descriptor (good packet)
// and it reads ring_full / desc_full back from usb2_rx_buffer.
//
// Conventions
//   - One byte per clock from the PHY (60 MHz). One async active-low reset.
//   - The PHY inputs are NOT registered here: the in_* bus is wired straight
//     to the PHY ports. Only in_active_d and eop_seen are registers.
//   - "DONE" = the FSM cycle after eop. tx_* outputs and the verdict are valid
//     in DONE. Error pulses appear one cycle later.
//==============================================================================
/*module usb2_rx_fsm_err #(
    parameter int LIM_LS  = 1320,  // turn-around limits, eop to sop, in clk cycles (60 MHz)
    parameter int LIM_FS  = 165,
    parameter int LIM_HS  = 102,
    parameter int LIM_HSX = 60     // speed = 11 (eUSB2V2), TTIMEOUT = 1 us
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic        rsp_expected,    // TX side: end of own IN data packet, ACK expected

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
    output logic [6:0]  info_addr,
    output logic [3:0]  info_ep,
    output logic        info_is_data,
    output logic        info_is_setup,
    output logic [10:0] info_len,

    // ---- to TX side (valid in the DONE cycle)
    output logic        bt_pid_valid,        // 1 clk, one cycle after rx_byte (PID byte): PID check good
    output logic        tx_pid_valid,
    output logic        tx_ack,
    output logic        tx_err,

    // ---- error reporting
    output logic [9:0]  rx_err_flags,        // 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop, 8 line, 9 timeout

    // ---- SOF
    output logic        rx_sof_valid
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam logic [4:0] S_IDLE    = 5'd0,
                           S_OUT     = 5'd1,
                           S_IN      = 5'd2,
                           S_SETUP   = 5'd3,
                           S_PING    = 5'd4,
                           S_SOF     = 5'd5,
                           S_TOK_B2  = 5'd6,
                           S_SOF_B2  = 5'd7,
                           S_TOK_END = 5'd8,
                           S_DATA0   = 5'd9,
                           S_DATA1   = 5'd10,
                           S_DATA2   = 5'd11,
                           S_MDATA   = 5'd12,
                           S_ACK     = 5'd13,
                           S_IGN     = 5'd14,
                           S_PID_ERR = 5'd15,
                           S_DONE    = 5'd16,
                           S_ERROR   = 5'd17;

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
    logic [4:0]  state, state_next, ended_in_state;
    logic        in_body_state, decode_cycle;
    logic [4:0]  decoded_state;
    logic [4:0]  state_after_byte;       // state this body byte moves the FSM to (eop on last byte)

    // per-packet registers
    logic [3:0]  pkt_pid;
    logic [10:0] pkt_byte_cnt;           // counts the PID too, saturates at 2047
    logic [4:0]  crc5, crc5_next;
    logic [15:0] crc16, crc16_next;
    logic [7:0]  tok_byte1;              // token byte 1: {ENDP[0], ADDR[6:0]} / frame[7:0]
    logic [2:0]  tok_byte2_low;          // token byte 2 [2:0]: ENDP[3:1] / frame[10:8]

    // error latches
    logic        lat_pid_err, lat_stuff_err, lat_sync_err, lat_align_err;
    logic        lat_len_err, lat_stuff_in_pid, lat_ovf_err, lat_line_err;

    // token context
    logic        ctx_valid;
    logic [3:0]  ctx_ep;
    logic [6:0]  ctx_addr;
    logic        ctx_set_now, ctx_set_setup;
    logic        ctx_valid_eff, ctx_setup_eff;

    // timers
    logic        data_wait, ack_wait;
    logic [10:0] data_cnt, ack_cnt;
    logic [10:0] turnaround_limit;
    logic        data_timeout, ack_timeout;
    logic        rx_data_tmo, rx_ack_tmo;      // internal timeout pulses (no longer ports)
    logic        timeout_err;                  // either timeout: rx_err_flags[9]

    // verdict
    logic        ended_tok_end, ended_sof, ended_token, ended_data, ended_ack, ended_ignored, ended_short;
    logic        ign_stuff_in_pid;
    logic        flag_sync, flag_pid, flag_crc5, flag_crc16, flag_stuff, flag_len, flag_align, flag_line, flag_ign;
    logic        flag_false_eop;
    logic        flag_ovf;
    logic        data_too_short, setup_len_bad, data_too_long;
    logic [10:0] payload_len_max;
    logic [8:0]  err_flags_comb;         // combinational packet flags (bits 0..8), registered into rx_err_flags
    logic        verdict_err, verdict_ign, verdict_good, verdict_sof_valid, verdict_pkt_valid;
    logic        pkt_err_hard, pkt_err_soft;
    logic        token_ctx_set, mdata_ctx_set;

    // misc
    logic        speed_is_ls, speed_is_hs, speed_is_hsx;
    logic        body_byte_valid, is_data_state;
    logic        pid_check_ok;
    logic        phy_flag_en, in_ign_now, stuff_err_in_pid_byte;

    assign speed_is_ls  = (speed == 2'b00);
    assign speed_is_hs  = speed[1];
    assign speed_is_hsx = (speed == 2'b11);
   //logic        rx_err;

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
            if (in_sop)      eop_seen <= 1'b0;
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

    // A sop in IDLE, DONE or ERROR is decoded in that cycle (section 5.8.5)
    assign decode_cycle = in_sop & in_valid & ~in_body_state;

    // context as seen by the decode cycle: a token accepted in this very DONE cycle counts
    assign ctx_valid_eff = ctx_valid | ctx_set_now;
    assign ctx_setup_eff = ctx_set_now ? ctx_set_setup   : ctx_is_setup;

    // PID decode, section 5.8.2. The PID group (PID[1:0]) decides the packet format:
    // 01 token (3 bytes), 10 handshake (1 byte), 11 data (variable), 00 special.
    always_comb begin
        if (!pid_check_ok) begin
            decoded_state = S_PID_ERR;
        end else begin
            case (in_byte[3:0])
                PID_OUT:   decoded_state = S_OUT;
                PID_IN:    decoded_state = S_IN;
                PID_SETUP: decoded_state = S_SETUP;
                PID_PING:  decoded_state = speed_is_hs ? S_PING : S_IGN;
                PID_SOF:   decoded_state = speed_is_ls ? S_IGN  : S_SOF;
                PID_DATA0: decoded_state = ctx_valid_eff                                  ? S_DATA0 : S_IGN;
                PID_DATA1: decoded_state = (ctx_valid_eff & ~ctx_setup_eff)               ? S_DATA1 : S_IGN;
                PID_DATA2: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA2 : S_IGN;
                PID_MDATA: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_MDATA : S_IGN;
                PID_ACK:   decoded_state = ack_wait ? S_ACK : S_IGN;
                default:   decoded_state = S_IGN;   // NAK, STALL, NYET, PRE/ERR, SPLIT
            endcase
        end
    end

    // State the FSM reaches once the byte being received in this cycle is consumed.
    // Used when eop arrives together with the last byte of the packet.
    always_comb begin
        case (state)
            S_OUT, S_IN, S_SETUP, S_PING: state_after_byte = S_TOK_B2;
            S_SOF:                        state_after_byte = S_SOF_B2;
            S_TOK_B2, S_SOF_B2:           state_after_byte = S_TOK_END;
            default:                      state_after_byte = state;
        endcase
    end

    // next state
    always_comb begin
        state_next = state;
        case (state)
            S_IDLE: begin
                if (decode_cycle) state_next = decoded_state;
            end
            S_DONE: begin
                state_next = verdict_err ? S_ERROR : S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            S_ERROR: begin
                state_next = S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            default: begin                      // every body state
                if (pkt_abort)      state_next = S_IDLE;
                else if (in_eop)    state_next = S_DONE;
                else if (in_valid) begin
                    case (state)
                        S_OUT, S_IN, S_SETUP, S_PING: state_next = S_TOK_B2;
                        S_SOF:                        state_next = S_SOF_B2;
                        S_TOK_B2, S_SOF_B2:           state_next = S_TOK_END;
                        default:                      state_next = state;
                    endcase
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
            // which body state ended; if eop comes with the last byte, that byte counts
            if (in_body_state && in_eop && !pkt_abort) begin
                ended_in_state <= in_valid ? state_after_byte : state;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-packet datapath
    //   - pkt_byte_cnt counts the PID too and saturates at 2047
    //   - CRC engines are seeded at the decode cycle; the PID is never included
    //   - token fields are held in shadow registers and used only after the CRC5 check
    //--------------------------------------------------------------------------
    assign body_byte_valid = in_valid & in_body_state;
    assign is_data_state   = (state >= S_DATA0) && (state <= S_MDATA);

    // CRC5: x^5 + x^2 + 1, bits fed LSB first. CRC16: x^16 + x^15 + x^2 + 1.
    always_comb begin
        crc5_next  = crc5;
        crc16_next = crc16;
        for (int i = 0; i < 8; i++) begin
            crc5_next  = {crc5_next[3:0], 1'b0}   ^ ((crc5_next[4]   ^ in_byte[i]) ? 5'b00101   : 5'b00000);
            crc16_next = {crc16_next[14:0], 1'b0} ^ ((crc16_next[15] ^ in_byte[i]) ? 16'h8005   : 16'h0000);
        end
    end

    // Delay-line control for usb2_rx_buffer: once PID + 2 bytes have arrived, every
    // new byte pushes the oldest held byte out. That byte is payload; the last two
    // bytes (CRC16) stay in the delay line at eop.
    assign payload_byte_take = body_byte_valid & is_data_state;
    assign payload_push      = payload_byte_take & (pkt_byte_cnt >= 11'd3);

    // stuff_err in the PID byte: same cycle as the PID byte, or after it and before byte 2
    assign stuff_err_in_pid_byte = decode_cycle | ((pkt_byte_cnt == 11'd1) & ~in_valid);

    // IGN masks the PHY flags
    assign in_ign_now  = decode_cycle ? (decoded_state == S_IGN) : (state == S_IGN);
    assign phy_flag_en = (in_active | in_eop) & ~in_ign_now;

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
            end
            //---------------- one byte in a body state
            else if (body_byte_valid) begin
                if (pkt_byte_cnt != 11'h7FF) pkt_byte_cnt <= pkt_byte_cnt + 11'd1;
                case (state)
                    S_OUT, S_IN, S_SETUP, S_PING, S_SOF: begin     // token byte 1
                        crc5      <= crc5_next;
                        tok_byte1 <= in_byte;
                    end
                    S_TOK_B2, S_SOF_B2: begin                      // token byte 2
                        crc5          <= crc5_next;
                        tok_byte2_low <= in_byte[2:0];
                    end
                    S_TOK_END, S_ACK: begin                        // extra byte: token > 3, handshake > 1
                        lat_len_err <= 1'b1;
                    end
                    S_DATA0, S_DATA1, S_DATA2, S_MDATA: begin
                        crc16 <= crc16_next;                       // payload and CRC16 both go through
                        if (payload_push) begin                    // oldest byte is payload
                            if (payload_cnt == 11'h7FF) lat_len_err <= 1'b1;   // counter would overflow
                            else                        payload_cnt <= payload_cnt + 11'd1;
                            if (~ctx_is_setup & ring_full) lat_ovf_err <= 1'b1;  // no room in the ring
                        end
                    end
                    default: ;
                endcase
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


        end
    end

    // An error that already makes the packet unusable. Gates the payload write.
    //   hard: PID, sync, length, stuff-in-PID, ring overflow  - the packet is always dropped
    //   soft: PHY line error (line_err), bit-stuff, align (and CRC16, judged at eop)
    //         - the packet is dropped (the receiver is endpoint-type agnostic: no isochronous exception)
    assign pkt_err_hard = lat_pid_err | lat_sync_err | lat_len_err | lat_stuff_in_pid | lat_ovf_err;
    assign pkt_err_soft = in_rx_err | in_line_err | lat_stuff_err | lat_align_err | lat_line_err;
    assign pkt_err_any  = pkt_err_hard | pkt_err_soft;

    //--------------------------------------------------------------------------
    // Error calculation and packet verdict, evaluated in DONE on the whole packet
    //--------------------------------------------------------------------------
    assign verdict_done = (state == S_DONE);

    assign ended_tok_end = (ended_in_state == S_TOK_END);
    assign ended_sof     = ended_tok_end & (pkt_pid == PID_SOF);
    assign ended_token   = ended_tok_end & (pkt_pid != PID_SOF);
    assign ended_data    = (ended_in_state >= S_DATA0) && (ended_in_state <= S_MDATA);
    assign ended_ack     = (ended_in_state == S_ACK);
    assign ended_ignored = (ended_in_state == S_IGN);
    assign ended_short   = (ended_in_state >= S_OUT) && (ended_in_state <= S_SOF_B2);  // eop before byte 3 (false or early eop)

    // No endpoint table / endpoint type in this block: every well-formed token is accepted.
    // Address, endpoint, type and max-packet-size filtering is done by block 10 / the TX side.

    // stuff error in the PID byte: packet is ignored (Table 8-8); PID error has priority
    assign ign_stuff_in_pid = lat_stuff_in_pid & ~lat_pid_err;

    // length rules
    //   pkt_byte_cnt counts the PID, so a data packet needs at least 3 bytes (PID + CRC16)
    // qualified with verdict_done: ended_in_state is the previous packet's end state until the
    // new packet ends, while pkt_byte_cnt restarts at the new packet's PID. Outside DONE the two
    // disagree and would give a one-clock false pulse.
    assign data_too_short = verdict_done & ended_data & (pkt_byte_cnt < 11'd2);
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
    assign flag_crc16 = ended_data & ~data_too_short & (crc16 != 16'h800D);
    assign flag_stuff = lat_stuff_err;
    assign flag_len   = lat_len_err | ended_short | data_too_short | setup_len_bad |
                        data_too_long | lat_ovf_err | flag_ovf;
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
    assign verdict_err       = verdict_done & (|{err_flags_comb[8], err_flags_comb[6:0]});
    assign verdict_ign       = verdict_done & ~verdict_err & flag_ign;
    assign verdict_good      = verdict_done & ~verdict_err & ~verdict_ign;

    assign verdict_pkt_valid = verdict_good & (ended_token | ended_data | ended_ack);   // not for SOF
    assign verdict_sof_valid = verdict_good & ended_sof;

    assign pkt_deliver   = verdict_pkt_valid;

    // commands for usb2_rx_buffer
    assign pkt_drop     = pkt_abort | verdict_err | verdict_ign;
    assign data_commit  = pkt_deliver & ended_data & ~ctx_is_setup;
    assign setup_start  = verdict_pkt_valid & ended_data &  ctx_is_setup;

    // descriptor content: a data packet takes address / endpoint / type from the token context
    assign info_pid      = pkt_pid;
    assign info_addr     = ended_data ? ctx_addr : tok_byte1[6:0];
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
            ctx_addr     <= 7'd0;
        end else begin
            if (data_timeout) ctx_valid <= 1'b0;
            if (ctx_set_now)  ctx_valid <= 1'b1;
            if (token_ctx_set) begin
                ctx_is_setup <= (pkt_pid == PID_SETUP);
                ctx_ep       <= {tok_byte2_low, tok_byte1[7]};
                ctx_addr     <= tok_byte1[6:0];
            end
            if (decode_cycle) ctx_valid <= 1'b0;      // single use: every sop consumes it
        end
    end

    //--------------------------------------------------------------------------
    // Handshake information for the TX side: combinational, valid in DONE.
    //--------------------------------------------------------------------------
    assign tx_pid_valid = verdict_pkt_valid & (ended_token | ended_data);
    assign tx_ack       = verdict_pkt_valid & ended_ack;
    assign tx_err       = verdict_err;                                             // only tx_err for an errored packet

    //--------------------------------------------------------------------------
    // Error outputs. All registered together, so the pulses and the flags line
    // up (one cycle after DONE, also when a sop replaced ERROR).
    //   - rx_err_flags is loaded on an error and held until the next
    //     sop clears it. A load in the same cycle as the clear wins.
    //   - rx_err_flags[9] (timeout_err) is set when a turn-around timer expires (data after
    //     OUT/SETUP, or host ACK). It is OR-ed in, held until the next sop, and gives
    //     no rx_pkt_err pulse: there is no packet to judge.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_err_flags <= 10'd0;
        end else begin
            if (decode_cycle)                 rx_err_flags <= 10'd0;
            if (timeout_err)                  rx_err_flags[9]   <= 1'b1;
            if (verdict_err)                  rx_err_flags[8:0] <= err_flags_comb;   // an ignored packet has no flags
        end
    end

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
    // Turn-around timers (eop to sop, in clk cycles)
    //--------------------------------------------------------------------------
    assign turnaround_limit = (speed == 2'b00) ? 11'(LIM_LS) :
                              (speed == 2'b01) ? 11'(LIM_FS) :
                              (speed == 2'b10) ? 11'(LIM_HS) : 11'(LIM_HSX);

    assign data_timeout = data_wait & (data_cnt >= turnaround_limit);
    assign ack_timeout  = ack_wait  & (ack_cnt  >= turnaround_limit);

    // The wait flag clears in the cycle after the limit is reached, so each
    // timeout is a one clock pulse. A sop in the same cycle cancels the wait,
    // but the pulse is still seen for that cycle only if the limit was reached.
    assign rx_data_tmo = data_timeout & ~decode_cycle;
    assign rx_ack_tmo  = ack_timeout  & ~decode_cycle;
    assign timeout_err = rx_data_tmo | rx_ack_tmo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_wait <= 1'b0;
            data_cnt  <= 11'd0;
            ack_wait  <= 1'b0;
            ack_cnt   <= 11'd0;
        end else begin
            // data wait: starts at the verdict of an accepted OUT/SETUP (or MDATA at speed 11)
            if (ctx_set_now) begin
                data_wait <= 1'b1;
                data_cnt  <= 11'd0;
            end else if (data_timeout) begin
                data_wait <= 1'b0;
            end else if (data_wait) begin
                data_cnt  <= data_cnt + 11'd1;
            end
            // ack wait: starts at rsp_expected
            if (rsp_expected) begin
                ack_wait <= 1'b1;
                ack_cnt  <= 11'd0;
            end else if (ack_timeout) begin
                ack_wait <= 1'b0;
            end else if (ack_wait) begin
                ack_cnt  <= ack_cnt + 11'd1;
            end
            // both stop at the next sop
            if (decode_cycle) begin
                data_wait <= 1'b0;
                ack_wait  <= 1'b0;
            end
        end
    end

endmodule*/
//==============================================================================
// usb2_rx_fsm_err.sv
//
// USB 2.0 / eUSB2V2 device RX protocol layer - module 1 of 3
//   FSM + error calculation:
//     byte intake, PID check, receive FSM, per-packet datapath (CRC5, CRC16,
//     length counters), error latches, packet verdict, token context,
//     turn-around timers, error / handshake outputs.
//
// It does NOT store any payload. It tells usb2_rx_buffer what to do:
//     payload_push / payload_byte_take   a payload byte is leaving the delay line
//     pkt_drop                           roll the payload ring back
//     data_commit / setup_start          keep the payload / start SETUP stream
//     pkt_deliver + info_*               queue one descriptor (good packet)
// and it reads ring_full / desc_full back from usb2_rx_buffer.
//
// Conventions
//   - One byte per clock from the PHY (60 MHz). One async active-low reset.
//   - The PHY inputs are NOT registered here: the in_* bus is wired straight
//     to the PHY ports. Only in_active_d and eop_seen are registers.
//   - "DONE" = the FSM cycle after eop. tx_* outputs and the verdict are valid
//     in DONE. Error pulses appear one cycle later.
//==============================================================================
module usb2_rx_fsm_err #(
    parameter int LIM_LS  = 1320,  // turn-around limits, eop to sop, in clk cycles (60 MHz)
    parameter int LIM_FS  = 165,
    parameter int LIM_HS  = 102,
    parameter int LIM_HSX = 60     // speed = 11 (eUSB2V2), TTIMEOUT = 1 us
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic        rsp_expected,    // TX side: end of own IN data packet, ACK expected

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
    output logic [6:0]  info_addr,
    output logic [3:0]  info_ep,
    output logic        info_is_data,
    output logic        info_is_setup,
    output logic [10:0] info_len,

    // ---- to TX side (valid in the DONE cycle)
    output logic        bt_pid_valid,        // 1 clk, one cycle after rx_byte (PID byte): PID check good
    output logic        tx_pid_valid,
    output logic        tx_ack,
    output logic        tx_err,

    // ---- error reporting
    output logic [9:0]  rx_err_flags,        // 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop, 8 line, 9 timeout

    // ---- CRC16 result, same cycle as the last byte / eop
   // output logic        rx_crc16_err,        // comb, 1 clk: CRC16 of this data packet is wrong (eop cycle)

    // ---- SOF
    output logic        rx_sof_valid
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam logic [4:0] S_IDLE    = 5'd0,
                           S_OUT     = 5'd1,
                           S_IN      = 5'd2,
                           S_SETUP   = 5'd3,
                           S_PING    = 5'd4,
                           S_SOF     = 5'd5,
                           S_TOK_B2  = 5'd6,
                           S_SOF_B2  = 5'd7,
                           S_TOK_END = 5'd8,
                           S_DATA0   = 5'd9,
                           S_DATA1   = 5'd10,
                           S_DATA2   = 5'd11,
                           S_MDATA   = 5'd12,
                           S_ACK     = 5'd13,
                           S_IGN     = 5'd14,
                           S_PID_ERR = 5'd15,
                           S_DONE    = 5'd16,
                           S_ERROR   = 5'd17;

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
    logic [4:0]  state, state_next, ended_in_state;
    logic        in_body_state, decode_cycle;
    logic [4:0]  decoded_state;
    logic [4:0]  state_after_byte;       // state this body byte moves the FSM to (eop on last byte)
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

    // token context
    logic        ctx_valid;
    logic [3:0]  ctx_ep;
    logic [6:0]  ctx_addr;
    logic        ctx_set_now, ctx_set_setup;
    logic        ctx_valid_eff, ctx_setup_eff;

    // timers
    logic        data_wait, ack_wait;
    logic [10:0] data_cnt, ack_cnt;
    logic [10:0] turnaround_limit;
    logic        data_timeout, ack_timeout;
    logic        rx_data_tmo, rx_ack_tmo;      // internal timeout pulses (no longer ports)
    logic        timeout_err;                  // either timeout: rx_err_flags[9]

    // verdict
    logic        ended_tok_end, ended_sof, ended_token, ended_data, ended_ack, ended_ignored, ended_short;
    logic        ign_stuff_in_pid;
    logic        flag_sync, flag_pid, flag_crc5, flag_crc16, flag_stuff, flag_len, flag_align, flag_line, flag_ign;
    logic        flag_false_eop;
    logic        flag_ovf;
    logic        data_too_short, setup_len_bad, data_too_long;
    logic [10:0] payload_len_max;
    logic [8:0]  err_flags_comb;         // combinational packet flags (bits 0..8), registered into rx_err_flags
    logic        verdict_err, verdict_ign, verdict_good, verdict_sof_valid, verdict_pkt_valid;
    logic        pkt_err_hard, pkt_err_soft;
    logic        token_ctx_set, mdata_ctx_set;

    // misc
    logic        speed_is_ls, speed_is_hs, speed_is_hsx;
    logic        body_byte_valid, is_data_state;
    logic        pid_check_ok;
    logic        phy_flag_en, in_ign_now, stuff_err_in_pid_byte;

    assign speed_is_ls  = (speed == 2'b00);
    assign speed_is_hs  = speed[1];
    assign speed_is_hsx = (speed == 2'b11);
   //logic        rx_err;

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
            if (in_sop)      eop_seen <= 1'b0;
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

    // A sop in IDLE, DONE or ERROR is decoded in that cycle (section 5.8.5)
    assign decode_cycle = in_sop & in_valid & ~in_body_state;

    // context as seen by the decode cycle: a token accepted in this very DONE cycle counts
    assign ctx_valid_eff = ctx_valid | ctx_set_now;
    assign ctx_setup_eff = ctx_set_now ? ctx_set_setup   : ctx_is_setup;

    // PID decode, section 5.8.2. The PID group (PID[1:0]) decides the packet format:
    // 01 token (3 bytes), 10 handshake (1 byte), 11 data (variable), 00 special.
    always_comb begin
        if (!pid_check_ok) begin
            decoded_state = S_PID_ERR;
        end else begin
            case (in_byte[3:0])
                PID_OUT:   decoded_state = S_OUT;
                PID_IN:    decoded_state = S_IN;
                PID_SETUP: decoded_state = S_SETUP;
                PID_PING:  decoded_state = speed_is_hs ? S_PING : S_IGN;
                PID_SOF:   decoded_state = speed_is_ls ? S_IGN  : S_SOF;
                PID_DATA0: decoded_state = ctx_valid_eff                                  ? S_DATA0 : S_IGN;
                PID_DATA1: decoded_state = (ctx_valid_eff & ~ctx_setup_eff)               ? S_DATA1 : S_IGN;
                PID_DATA2: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_DATA2 : S_IGN;
                PID_MDATA: decoded_state = (speed_is_hs & ctx_valid_eff & ~ctx_setup_eff) ? S_MDATA : S_IGN;
                PID_ACK:   decoded_state = ack_wait ? S_ACK : S_IGN;
                default:   decoded_state = S_IGN;   // NAK, STALL, NYET, PRE/ERR, SPLIT
            endcase
        end
    end

    // State the FSM reaches once the byte being received in this cycle is consumed.
    // Used when eop arrives together with the last byte of the packet.
    always_comb begin
        case (state)
            S_OUT, S_IN, S_SETUP, S_PING: state_after_byte = S_TOK_B2;
            S_SOF:                        state_after_byte = S_SOF_B2;
            S_TOK_B2, S_SOF_B2:           state_after_byte = S_TOK_END;
            default:                      state_after_byte = state;
        endcase
    end

    // next state
    always_comb begin
        state_next = state;
        case (state)
            S_IDLE: begin
                if (decode_cycle) state_next = decoded_state;
            end
            S_DONE: begin
                state_next = verdict_err ? S_ERROR : S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            S_ERROR: begin
                state_next = S_IDLE;
                if (decode_cycle) state_next = decoded_state;
            end
            default: begin                      // every body state
                if (pkt_abort)      state_next = S_IDLE;
                else if (in_eop)    state_next = S_DONE;
                else if (in_valid) begin
                    case (state)
                        S_OUT, S_IN, S_SETUP, S_PING: state_next = S_TOK_B2;
                        S_SOF:                        state_next = S_SOF_B2;
                        S_TOK_B2, S_SOF_B2:           state_next = S_TOK_END;
                        default:                      state_next = state;
                    endcase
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
            // which body state ended; if eop comes with the last byte, that byte counts
            if (in_body_state && in_eop && !pkt_abort) begin
                ended_in_state <= in_valid ? state_after_byte : state;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Per-packet datapath
    //   - pkt_byte_cnt counts the PID too and saturates at 2047
    //   - CRC engines are seeded at the decode cycle; the PID is never included
    //   - token fields are held in shadow registers and used only after the CRC5 check
    //--------------------------------------------------------------------------
    assign body_byte_valid = in_valid & in_body_state;
    assign is_data_state   = (state >= S_DATA0) && (state <= S_MDATA);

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
    // (payload_push), 8 bits per byte (crc16_next above, byte_hist[15:8]).
    // On the last byte (eop in the same cycle as the byte) the two CRC16 bytes are
    //     first CRC byte  = byte_sr[15:8]    second CRC byte = byte_sr[7:0] = in_byte (this cycle)
    // and crc16_next already includes the last payload byte (pushed in this same cycle).
    // All 16 bits of the pair go through the engine, first byte's LSB first, then the second:
    // the register must end at the CRC16 residual 800Dh.
    assign crc_pair = {byte_sr[7:0], byte_sr[15:8]};   // bit 0 = first byte's LSB ... bit 15 = second byte's MSB
    always_comb begin
        crc16_final = payload_push ? crc16_next : crc16;   // no payload byte leaves for a zero-length packet
        for (int i = 0; i < 16; i++) begin
            crc16_final = {crc16_final[14:0], 1'b0} ^ ((crc16_final[15] ^ crc_pair[i]) ? 16'h8005 : 16'h0000);
        end
    end
    // pkt_byte_cnt (PID counted) is still the count before this byte: PID + 2 CRC bytes
    // needs at least 2 already, otherwise the history holds stale data
    assign crc16_chk_bad = (crc16_final != 16'h800D) | (pkt_byte_cnt < 11'd2);

    // CRC16 check output: checked and given in the eop cycle itself (eop = 1 with the last
    // byte). One clock pulse, aligned with eop; crc16_bad keeps the result for the DONE verdict.
    assign rx_crc16_err = in_eop & body_byte_valid & is_data_state & crc16_chk_bad;

    // Delay-line control for usb2_rx_buffer: once PID + 2 bytes have arrived, every
    // new byte pushes the oldest held byte out. That byte is payload; the last two
    // bytes (CRC16) stay in the delay line at eop.
    assign payload_byte_take = body_byte_valid & is_data_state;
    assign payload_push      = payload_byte_take & (pkt_byte_cnt >= 11'd3);

    // stuff_err in the PID byte: same cycle as the PID byte, or after it and before byte 2
    assign stuff_err_in_pid_byte = decode_cycle | ((pkt_byte_cnt == 11'd1) & ~in_valid);

    // IGN masks the PHY flags
    assign in_ign_now  = decode_cycle ? (decoded_state == S_IGN) : (state == S_IGN);
    assign phy_flag_en = (in_active | in_eop) & ~in_ign_now;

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
                crc16_bad        <= 1'b0;
            end
            //---------------- one byte in a body state
            else if (body_byte_valid) begin
                if (pkt_byte_cnt != 11'h7FF) pkt_byte_cnt <= pkt_byte_cnt + 11'd1;
                case (state)
                    S_OUT, S_IN, S_SETUP, S_PING, S_SOF: begin     // token byte 1
                        crc5      <= crc5_next;
                        tok_byte1 <= in_byte;
                    end
                    S_TOK_B2, S_SOF_B2: begin                      // token byte 2
                        crc5          <= crc5_next;
                        tok_byte2_low <= in_byte[2:0];
                    end
                    S_TOK_END, S_ACK: begin                        // extra byte: token > 3, handshake > 1
                        lat_len_err <= 1'b1;
                    end
                    S_DATA0, S_DATA1, S_DATA2, S_MDATA: begin
                        if (in_eop) crc16_bad <= crc16_chk_bad;    // last byte: compare the CRC16 pair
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
            //---------------- eop: the CRC16 was checked in this cycle (crc16_chk_bad), so the
            //                 engine is re-seeded now; it wins over the payload update above
            if (in_eop) crc16 <= 16'hFFFF;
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


        end
    end

    // An error that already makes the packet unusable. Gates the payload write.
    //   hard: PID, sync, length, stuff-in-PID, ring overflow  - the packet is always dropped
    //   soft: PHY line error (line_err), bit-stuff, align (and CRC16, judged at eop)
    //         - the packet is dropped (the receiver is endpoint-type agnostic: no isochronous exception)
    assign pkt_err_hard = lat_pid_err | lat_sync_err | lat_len_err | lat_stuff_in_pid | lat_ovf_err;
    assign pkt_err_soft = in_rx_err | in_line_err | lat_stuff_err | lat_align_err | lat_line_err;
    assign pkt_err_any  = pkt_err_hard | pkt_err_soft;

    //--------------------------------------------------------------------------
    // Error calculation and packet verdict, evaluated in DONE on the whole packet
    //--------------------------------------------------------------------------
    assign verdict_done = (state == S_DONE);

    assign ended_tok_end = (ended_in_state == S_TOK_END);
    assign ended_sof     = ended_tok_end & (pkt_pid == PID_SOF);
    assign ended_token   = ended_tok_end & (pkt_pid != PID_SOF);
    assign ended_data    = (ended_in_state >= S_DATA0) && (ended_in_state <= S_MDATA);
    assign ended_ack     = (ended_in_state == S_ACK);
    assign ended_ignored = (ended_in_state == S_IGN);
    assign ended_short   = (ended_in_state >= S_OUT) && (ended_in_state <= S_SOF_B2);  // eop before byte 3 (false or early eop)

    // No endpoint table / endpoint type in this block: every well-formed token is accepted.
    // Address, endpoint, type and max-packet-size filtering is done by block 10 / the TX side.

    // stuff error in the PID byte: packet is ignored (Table 8-8); PID error has priority
    assign ign_stuff_in_pid = lat_stuff_in_pid & ~lat_pid_err;

    // length rules
    //   pkt_byte_cnt counts the PID, so a data packet needs at least 3 bytes (PID + CRC16)
    // qualified with verdict_done: ended_in_state is the previous packet's end state until the
    // new packet ends, while pkt_byte_cnt restarts at the new packet's PID. Outside DONE the two
    // disagree and would give a one-clock false pulse.
    assign data_too_short = verdict_done & ended_data & (pkt_byte_cnt < 11'd2);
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
                        data_too_long | lat_ovf_err | flag_ovf;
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
    assign verdict_err       = verdict_done & (|{err_flags_comb[8], err_flags_comb[6:0]});
    assign verdict_ign       = verdict_done & ~verdict_err & flag_ign;
    assign verdict_good      = verdict_done & ~verdict_err & ~verdict_ign;

    assign verdict_pkt_valid = verdict_good & (ended_token | ended_data | ended_ack);   // not for SOF
    assign verdict_sof_valid = verdict_good & ended_sof;

    assign pkt_deliver   = verdict_pkt_valid;

    // commands for usb2_rx_buffer
    assign pkt_drop     = pkt_abort | verdict_err | verdict_ign;
    assign data_commit  = pkt_deliver & ended_data & ~ctx_is_setup;
    assign setup_start  = verdict_pkt_valid & ended_data &  ctx_is_setup;

    // descriptor content: a data packet takes address / endpoint / type from the token context
    assign info_pid      = pkt_pid;
    assign info_addr     = ended_data ? ctx_addr : tok_byte1[6:0];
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
            ctx_addr     <= 7'd0;
        end else begin
            if (data_timeout) ctx_valid <= 1'b0;
            if (ctx_set_now)  ctx_valid <= 1'b1;
            if (token_ctx_set) begin
                ctx_is_setup <= (pkt_pid == PID_SETUP);
                ctx_ep       <= {tok_byte2_low, tok_byte1[7]};
                ctx_addr     <= tok_byte1[6:0];
            end
            if (decode_cycle) ctx_valid <= 1'b0;      // single use: every sop consumes it
        end
    end

    //--------------------------------------------------------------------------
    // Handshake information for the TX side: combinational, valid in DONE.
    //--------------------------------------------------------------------------
    assign tx_pid_valid = verdict_pkt_valid & (ended_token | ended_data);
    assign tx_ack       = verdict_pkt_valid & ended_ack;
    assign tx_err       = verdict_err;                                             // only tx_err for an errored packet

    //--------------------------------------------------------------------------
    // Error outputs. All registered together, so the pulses and the flags line
    // up (one cycle after DONE, also when a sop replaced ERROR).
    //   - rx_err_flags is loaded on an error and held until the next
    //     sop clears it. A load in the same cycle as the clear wins.
    //   - rx_err_flags[9] (timeout_err) is set when a turn-around timer expires (data after
    //     OUT/SETUP, or host ACK). It is OR-ed in, held until the next sop, and gives
    //     no rx_pkt_err pulse: there is no packet to judge.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_err_flags <= 10'd0;
        end else begin
            if (decode_cycle)                 rx_err_flags <= 10'd0;
            if (timeout_err)                  rx_err_flags[9]   <= 1'b1;
            if (verdict_err)                  rx_err_flags[8:0] <= err_flags_comb;   // an ignored packet has no flags
        end
    end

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
    // Turn-around timers (eop to sop, in clk cycles)
    //--------------------------------------------------------------------------
    assign turnaround_limit = (speed == 2'b00) ? 11'(LIM_LS) :
                              (speed == 2'b01) ? 11'(LIM_FS) :
                              (speed == 2'b10) ? 11'(LIM_HS) : 11'(LIM_HSX);

    assign data_timeout = data_wait & (data_cnt >= turnaround_limit);
    assign ack_timeout  = ack_wait  & (ack_cnt  >= turnaround_limit);

    // The wait flag clears in the cycle after the limit is reached, so each
    // timeout is a one clock pulse. A sop in the same cycle cancels the wait,
    // but the pulse is still seen for that cycle only if the limit was reached.
    assign rx_data_tmo = data_timeout & ~decode_cycle;
    assign rx_ack_tmo  = ack_timeout  & ~decode_cycle;
    assign timeout_err = rx_data_tmo | rx_ack_tmo;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_wait <= 1'b0;
            data_cnt  <= 11'd0;
            ack_wait  <= 1'b0;
            ack_cnt   <= 11'd0;
        end else begin
            // data wait: starts at the verdict of an accepted OUT/SETUP (or MDATA at speed 11)
            if (ctx_set_now) begin
                data_wait <= 1'b1;
                data_cnt  <= 11'd0;
            end else if (data_timeout) begin
                data_wait <= 1'b0;
            end else if (data_wait) begin
                data_cnt  <= data_cnt + 11'd1;
            end
            // ack wait: starts at rsp_expected
            if (rsp_expected) begin
                ack_wait <= 1'b1;
                ack_cnt  <= 11'd0;
            end else if (ack_timeout) begin
                ack_wait <= 1'b0;
            end else if (ack_wait) begin
                ack_cnt  <= ack_cnt + 11'd1;
            end
            // both stop at the next sop
            if (decode_cycle) begin
                data_wait <= 1'b0;
                ack_wait  <= 1'b0;
            end
        end
    end

endmodule
