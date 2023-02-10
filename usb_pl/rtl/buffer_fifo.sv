//==============================================================================
// usb2_rx_buffer.sv
//
// USB 2.0 / eUSB2V2 device RX protocol layer - module 2 of 3
//   Buffer: payload ring, descriptor FIFO, output registers, SETUP data path.
//
//   Payload ring: pending bytes are written while the packet is received.
//   Error / ignore / abort (pkt_drop): the write pointer rolls back to the packet start.
//   Error free (data_commit): the packet start moves to the write pointer. A descriptor
//   is queued for every good token / data packet / ACK (verdict_pkt_valid).
//   Descriptors are released to block 10 in order; the payload is then pushed one
//   byte per clock, no ready signal.
//   Ring protection: committed_cnt (committed, not yet streamed) plus pend_cnt
//   (this packet) never exceeds 4096; a byte that would exceed it is refused.
//
// All decisions (what is good, what is bad) are taken in usb2_rx_fsm_err; this
// module only stores and replays.
//
// X fix: rx_payload and setup_data come from un-reset memories (payload_q,
// setup_reg). They are now forced to 8'h00 whenever they are not valid, so
// both outputs are known from reset onwards.
//==============================================================================
/*module usb2_rx_buffer #(
    parameter int DESC_AW = 2      // descriptor FIFO depth = 2**DESC_AW packets
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- from usb2_rx_fsm_err: payload handling
    input  logic [7:0]  in_byte,             // registered PHY byte
    input  logic        payload_byte_take,   // a byte enters the 2-byte delay line
    input  logic        payload_push,        // oldest delay-line byte is payload
    input  logic [10:0] payload_cnt,         // payload bytes of this packet
    input  logic        pkt_err_any,         // packet already unusable: no ring write
    input  logic        ctx_is_setup,        // current data packet belongs to a SETUP token
    input  logic        pkt_drop,            // roll the ring back
    input  logic        data_commit,         // keep the payload of this packet
    input  logic        setup_start,         // stream the 8 setup bytes

    // ---- from usb2_rx_fsm_err: descriptor
    input  logic        verdict_done,        // FSM is in DONE
    input  logic        pkt_deliver,         // queue one descriptor (good packet, or isochronous data with soft errors)
    input  logic [3:0]  info_pid,
    input  logic [6:0]  info_addr,
    input  logic [3:0]  info_ep,
    input  logic        info_is_data,
    input  logic        info_is_setup,
    input  logic [10:0] info_len,

    // ---- status to usb2_rx_fsm_err
    output logic        ring_full,           // 4096 bytes in use
    output logic        desc_full,           // descriptor FIFO full

    // ---- to block 10 (and TX side for rx_pid)
   // output logic        rx_pkt_valid,
    output logic [3:0]  rx_pid,
    output logic [3:0]  rx_ep_num,
    output logic [6:0]  rx_addr,
    output logic [7:0]  rx_payload,
    output logic        rx_payload_valid,
    output logic        rx_payload_last,

    // ---- SETUP data to device
    output logic [7:0]  setup_data,
    output logic        setup_valid,
    output logic        setup_last
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam int DESC_N = 1 << DESC_AW;
    // descriptor: {pid(4), addr(7), ep(4), is_data(1), setup(1), len(11), start(12)}
    localparam int DESC_W = 4 + 7 + 4 + 1 + 1 + 11 + 12;

    //--------------------------------------------------------------------------
    // Declarations
    //--------------------------------------------------------------------------

    // payload ring
    logic [7:0]          payload_ring [0:4095];   // 4096 bytes
    logic [11:0]         ring_wr_ptr, pkt_start_ptr, stream_ptr, ring_rd_addr;
    logic [10:0]         stream_rem;
    logic                stream_busy, stream_start, ring_rd_en;
    logic                payload_valid_q, payload_last_q;
    logic [7:0]          payload_q;
    logic                ring_wr_en;
    logic [7:0]          dly_oldest, dly_newest;  // 2-byte delay line after the PID
    logic [12:0]         committed_cnt;           // committed bytes not yet streamed out
    logic [12:0]         pend_cnt;                // bytes of the packet being received
    logic [12:0]         ring_used;
logic        rx_pkt_valid;
    // descriptor FIFO and output registers
    logic [DESC_W-1:0]   desc_mem [0:DESC_N-1];
    logic [DESC_AW-1:0]  desc_wp, desc_rp;
    logic [DESC_AW:0]    desc_cnt;
    logic                desc_empty, desc_push, pkt_release;
    logic [DESC_W-1:0]   desc_in, desc_head;
    logic [3:0]          head_pid, head_ep;
    logic [6:0]          head_addr;
    logic                head_is_data, head_is_setup;
    logic [10:0]         head_len;
    logic [11:0]         head_start;
    logic [3:0]          out_pid, out_ep, last_pid;
    logic [6:0]          out_addr;

    // setup path
    logic [7:0]          setup_reg [0:7];
    logic                setup_wr_en, setup_running;
    logic [2:0]          setup_idx;

    //--------------------------------------------------------------------------
    // 2-byte delay line: the last two bytes (CRC16) stay here at eop and never
    // reach the ring. dly_oldest is the byte that is written when payload_push.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dly_oldest <= 8'd0;
            dly_newest <= 8'd0;
        end else if (payload_byte_take) begin
            dly_oldest <= dly_newest;
            dly_newest <= in_byte;
        end
    end

    //--------------------------------------------------------------------------
    // Payload ring write side
    //--------------------------------------------------------------------------
    assign ring_used = committed_cnt + pend_cnt;
    assign ring_full = (ring_used >= 13'd4096);     // 4096 bytes in use

    // payload goes to the ring, except SETUP data which goes to the 8-byte setup register
    assign ring_wr_en  = payload_push & ~ctx_is_setup & ~pkt_err_any & ~ring_full;
    assign setup_wr_en = payload_push &  ctx_is_setup & (payload_cnt < 11'd8);

    // memories: no reset
    always_ff @(posedge clk) begin
        if (ring_wr_en)  payload_ring[ring_wr_ptr]       <= dly_oldest;
        if (setup_wr_en) setup_reg[payload_cnt[2:0]]     <= dly_oldest;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ring_wr_ptr   <= '0;
            pkt_start_ptr <= '0;
            pend_cnt      <= 13'd0;
            committed_cnt <= 13'd0;
        end else begin
            if (ring_wr_en) ring_wr_ptr <= ring_wr_ptr + 1'b1;
            if (pkt_drop) begin
                ring_wr_ptr <= pkt_start_ptr;                             // roll back, packet dropped
            end else if (data_commit) begin
                pkt_start_ptr <= ring_wr_ptr;                             // CRC16 was never written
            end

            if (pkt_drop | data_commit) pend_cnt <= 13'd0;
            else if (ring_wr_en)        pend_cnt <= pend_cnt + 13'd1;

            // committed bytes: added at the commit, freed one per streamed byte
            committed_cnt <= committed_cnt
                             + (data_commit ? {2'b00, payload_cnt} : 13'd0)
                             - (ring_rd_en  ? 13'd1                : 13'd0);
        end
    end

    //--------------------------------------------------------------------------
    // Descriptor FIFO: one entry per good token / data packet / ACK, loaded at
    // the verdict. An entry is released when the previous payload stream has
    // ended, so the bytes always follow their own rx_pkt_valid. A release never
    // happens in a DONE cycle, so rx_pid is unambiguous.
    //--------------------------------------------------------------------------
    assign desc_empty  = (desc_cnt == '0);
    assign desc_full   = desc_cnt[DESC_AW];
    assign desc_push   = pkt_deliver;                 // fsm_err guarantees room (flag_ovf)
    assign pkt_release = ~desc_empty & ~stream_busy & ~payload_valid_q & ~verdict_done;

    assign desc_in = { info_pid,
                       info_addr,
                       info_ep,
                       info_is_data,
                       info_is_setup,
                       info_len,
                       pkt_start_ptr };

    always_ff @(posedge clk) begin
        if (desc_push) desc_mem[desc_wp] <= desc_in;  // memory: no reset
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            desc_wp  <= '0;
            desc_rp  <= '0;
            desc_cnt <= '0;
        end else begin
            if (desc_push)   desc_wp <= desc_wp + 1'b1;
            if (pkt_release) desc_rp <= desc_rp + 1'b1;
            case ({desc_push, pkt_release})
                2'b10:   desc_cnt <= desc_cnt + 1'b1;
                2'b01:   desc_cnt <= desc_cnt - 1'b1;
                default: ;
            endcase
        end
    end

    assign desc_head = desc_mem[desc_rp];
    assign {head_pid, head_addr, head_ep, head_is_data, head_is_setup, head_len, head_start} = desc_head;

    //--------------------------------------------------------------------------
    // Output registers: hold the released packet until the next release
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_pid     <= 4'd0;
            out_addr    <= 7'd0;
            out_ep      <= 4'd0;
        end else if (pkt_release) begin
            out_pid     <= head_pid;
            out_addr    <= head_addr;
            out_ep      <= head_ep;
        end
    end

    // immediate packet id for the TX side: in DONE it is info_pid, afterwards last_pid
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)            last_pid <= 4'd0;
        else if (verdict_done) last_pid <= info_pid;
    end

    assign rx_pkt_valid = pkt_release;
    assign rx_pid       = pkt_release  ? head_pid :
                          verdict_done ? info_pid : last_pid;   // TX side reads it with tx_pid_valid / tx_ack
    assign rx_addr      = pkt_release ? head_addr    : out_addr;
    assign rx_ep_num    = pkt_release ? head_ep      : out_ep;

    //--------------------------------------------------------------------------
    // Payload stream to block 10, one byte per clock, starts the cycle after rx_pkt_valid
    //--------------------------------------------------------------------------
    assign stream_start = pkt_release & head_is_data & ~head_is_setup & (head_len != 11'd0);
    assign ring_rd_en   = stream_start | stream_busy;
    assign ring_rd_addr = stream_start ? head_start : stream_ptr;

    // memory read register: no reset (output is gated with payload_valid_q below)
    always_ff @(posedge clk) begin
        if (ring_rd_en) payload_q <= payload_ring[ring_rd_addr];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stream_busy     <= 1'b0;
            stream_ptr      <= '0;
            stream_rem      <= 11'd0;
            payload_valid_q <= 1'b0;
            payload_last_q  <= 1'b0;
        end else begin
            payload_valid_q <= ring_rd_en;
            // last byte: the only byte of a 1-byte payload, or the read with stream_rem == 1
            payload_last_q  <= ring_rd_en & (stream_start ? (head_len == 11'd1) : (stream_rem == 11'd1));
            if (stream_start) begin
                stream_ptr  <= head_start + 1'b1;
                stream_rem  <= head_len - 11'd1;
                stream_busy <= (head_len > 11'd1);
            end else if (stream_busy) begin
                stream_ptr  <= stream_ptr + 1'b1;
                stream_rem  <= stream_rem - 11'd1;
                if (stream_rem == 11'd1) stream_busy <= 1'b0;
            end
        end
    end

    // FIX: payload_q is an un-reset memory register, so it is X until the first
    // ring read. Force the output to 0 whenever it is not valid.
    assign rx_payload       = payload_valid_q ? payload_q : 8'h00;
    assign rx_payload_valid = payload_valid_q;
    assign rx_payload_last  = payload_last_q;

    //--------------------------------------------------------------------------
    // SETUP data to the device: 8 bytes, starting the cycle after DONE
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            setup_running <= 1'b0;
            setup_idx     <= 3'd0;
        end else begin
            if (setup_start) begin
                setup_running <= 1'b1;
                setup_idx     <= 3'd0;
            end else if (setup_running) begin
                setup_idx <= setup_idx + 3'd1;
                if (setup_idx == 3'd7) setup_running <= 1'b0;
            end
        end
    end

    // FIX: setup_reg is an un-reset memory, X until a SETUP packet fills it.
    // Force the output to 0 whenever no SETUP stream is running.
    assign setup_valid = setup_running;
    assign setup_last  = setup_running & (setup_idx == 3'd7);
    assign setup_data  = setup_running ? setup_reg[setup_idx] : 8'h00;

endmodule*/


//==============================================================================
// usb2_rx_buffer.sv
//
// USB 2.0 / eUSB2V2 device RX protocol layer - module 2 of 3
//   Buffer: payload ring, descriptor FIFO, output registers, SETUP data path.
//
//   Payload ring: pending bytes are written while the packet is received.
//   Error / ignore / abort (pkt_drop): the write pointer rolls back to the packet start.
//   Error free (data_commit): the packet start moves to the write pointer. A descriptor
//   is queued for every good token / data packet / ACK (verdict_pkt_valid).
//   Descriptors are released to block 10 in order; the payload is then pushed one
//   byte per clock, no ready signal.
//   Ring protection: committed_cnt (committed, not yet streamed) plus pend_cnt
//   (this packet) never exceeds 4096; a byte that would exceed it is refused.
//
// All decisions (what is good, what is bad) are taken in usb2_rx_fsm_err; this
// module only stores and replays.
//
// X fix: rx_payload and setup_data come from un-reset memories (payload_q,
// setup_reg). They are now forced to 8'h00 whenever they are not valid, so
// both outputs are known from reset onwards.
//==============================================================================
module usb2_rx_buffer #(
    parameter int DESC_AW = 2      // descriptor FIFO depth = 2**DESC_AW packets
) (
    input  logic        clk,
    input  logic        rst_n,

    // ---- from usb2_rx_fsm_err: payload handling
    input  logic [7:0]  in_byte,             // registered PHY byte
    input  logic        payload_byte_take,   // a byte enters the 2-byte delay line
    input  logic        payload_push,        // oldest delay-line byte is payload
    input  logic [10:0] payload_cnt,         // payload bytes of this packet
    input  logic        pkt_err_any,         // packet already unusable: no ring write
    input  logic        ctx_is_setup,        // current data packet belongs to a SETUP token
    input  logic        pkt_drop,            // roll the ring back
    input  logic        data_commit,         // keep the payload of this packet
    input  logic        setup_start,         // stream the 8 setup bytes

    // ---- from usb2_rx_fsm_err: descriptor
    input  logic        verdict_done,        // FSM is in DONE
    input  logic        pkt_deliver,         // queue one descriptor (good packet, or isochronous data with soft errors)
   // input  logic [3:0]  info_pid,
    input  logic [3:0]  info_ep,
    input  logic        info_is_data,
    input  logic        info_is_setup,
    input  logic [10:0] info_len,

    // ---- status to usb2_rx_fsm_err
    output logic        ring_full,           // 4096 bytes in use
    output logic        desc_full,           // descriptor FIFO full

    // ---- to block 10 (and TX side for rx_pid)
   // output logic        rx_pkt_valid,
   // output logic [3:0]  rx_pid,
    output logic [3:0]  rx_ep_num,
    output logic [7:0]  rx_payload,
    output logic        rx_payload_valid,
    output logic        rx_payload_last,

    // ---- SETUP data to device
    output logic [7:0]  setup_data,
    output logic        setup_valid,
    output logic        setup_last
);

    //--------------------------------------------------------------------------
    // Constants
    //--------------------------------------------------------------------------
    localparam int DESC_N = 1 << DESC_AW;
    // descriptor: {pid(4), ep(4), is_data(1), setup(1), len(11), start(12)}
    localparam int DESC_W = 4 + 4 + 1 + 1 + 11 + 12;

    //--------------------------------------------------------------------------
    // Declarations
    //--------------------------------------------------------------------------

    // payload ring
    logic [7:0]          payload_ring [0:4095];   // 4096 bytes
    logic [11:0]         ring_wr_ptr, pkt_start_ptr, stream_ptr, ring_rd_addr;
    logic [10:0]         stream_rem;
    logic                stream_busy, stream_start, ring_rd_en;
    logic                payload_valid_q, payload_last_q;
    logic [7:0]          payload_q;
    logic                ring_wr_en;
    logic [7:0]          dly_oldest, dly_newest;  // 2-byte delay line after the PID
    logic [12:0]         committed_cnt;           // committed bytes not yet streamed out
    logic [12:0]         pend_cnt;                // bytes of the packet being received
    logic [12:0]         ring_used;
logic        rx_pkt_valid;
    // descriptor FIFO and output registers
    logic [DESC_W-1:0]   desc_mem [0:DESC_N-1];
    logic [DESC_AW-1:0]  desc_wp, desc_rp;
    logic [DESC_AW:0]    desc_cnt;
    logic                desc_empty, desc_push, pkt_release;
    logic [DESC_W-1:0]   desc_in, desc_head;
    logic [3:0]          head_pid, head_ep;
    logic                head_is_data, head_is_setup;
    logic [10:0]         head_len;
    logic [11:0]         head_start;
    logic [3:0]          out_pid, out_ep, last_pid;

    // setup path
    logic [7:0]          setup_reg [0:7];
    logic                setup_wr_en, setup_running;
    logic [2:0]          setup_idx;

    //--------------------------------------------------------------------------
    // 2-byte delay line: the last two bytes (CRC16) stay here at eop and never
    // reach the ring. dly_oldest is the byte that is written when payload_push.
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dly_oldest <= 8'd0;
            dly_newest <= 8'd0;
        end else if (payload_byte_take) begin
            dly_oldest <= dly_newest;
            dly_newest <= in_byte;
        end
    end

    //--------------------------------------------------------------------------
    // Payload ring write side
    //--------------------------------------------------------------------------
    assign ring_used = committed_cnt + pend_cnt;
    assign ring_full = (ring_used >= 13'd4096);     // 4096 bytes in use

    // payload goes to the ring, except SETUP data which goes to the 8-byte setup register
    assign ring_wr_en  = payload_push & ~ctx_is_setup & ~pkt_err_any & ~ring_full;
    assign setup_wr_en = payload_push &  ctx_is_setup & (payload_cnt < 11'd8);

    // memories: no reset
    always_ff @(posedge clk) begin
        if (ring_wr_en)  payload_ring[ring_wr_ptr]       <= dly_oldest;
        if (setup_wr_en) setup_reg[payload_cnt[2:0]]     <= dly_oldest;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ring_wr_ptr   <= '0;
            pkt_start_ptr <= '0;
            pend_cnt      <= 13'd0;
            committed_cnt <= 13'd0;
        end else begin
            if (ring_wr_en) ring_wr_ptr <= ring_wr_ptr + 1'b1;
            if (pkt_drop) begin
                ring_wr_ptr <= pkt_start_ptr;                             // roll back, packet dropped
            end else if (data_commit) begin
                pkt_start_ptr <= ring_wr_ptr;                             // CRC16 was never written
            end

            if (pkt_drop | data_commit) pend_cnt <= 13'd0;
            else if (ring_wr_en)        pend_cnt <= pend_cnt + 13'd1;

            // committed bytes: added at the commit, freed one per streamed byte
            committed_cnt <= committed_cnt
                             + (data_commit ? {2'b00, payload_cnt} : 13'd0)
                             - (ring_rd_en  ? 13'd1                : 13'd0);
        end
    end

    //--------------------------------------------------------------------------
    // Descriptor FIFO: one entry per good token / data packet / ACK, loaded at
    // the verdict. An entry is released when the previous payload stream has
    // ended, so the bytes always follow their own rx_pkt_valid. A release never
    // happens in a DONE cycle, so rx_pid is unambiguous.
    //--------------------------------------------------------------------------
    assign desc_empty  = (desc_cnt == '0);
    assign desc_full   = desc_cnt[DESC_AW];
    assign desc_push   = pkt_deliver;                 // fsm_err guarantees room (flag_ovf)
    assign pkt_release = ~desc_empty & ~stream_busy & ~payload_valid_q & ~verdict_done;

    assign desc_in = { info_ep,
                       info_is_data,
                       info_is_setup,
                       info_len,
                       pkt_start_ptr };

    always_ff @(posedge clk) begin
        if (desc_push) desc_mem[desc_wp] <= desc_in;  // memory: no reset
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            desc_wp  <= '0;
            desc_rp  <= '0;
            desc_cnt <= '0;
        end else begin
            if (desc_push)   desc_wp <= desc_wp + 1'b1;
            if (pkt_release) desc_rp <= desc_rp + 1'b1;
            case ({desc_push, pkt_release})
                2'b10:   desc_cnt <= desc_cnt + 1'b1;
                2'b01:   desc_cnt <= desc_cnt - 1'b1;
                default: ;
            endcase
        end
    end

    assign desc_head = desc_mem[desc_rp];
    assign {head_pid, head_ep, head_is_data, head_is_setup, head_len, head_start} = desc_head;

    //--------------------------------------------------------------------------
    // Output registers: hold the released packet until the next release
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_pid     <= 4'd0;
            out_ep      <= 4'd0;
        end else if (pkt_release) begin
            out_pid     <= head_pid;
            out_ep      <= head_ep;
        end
    end

    // immediate packet id for the TX side: in DONE it is info_pid, afterwards last_pid
  /*  always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)            last_pid <= 4'd0;
        else if (verdict_done) last_pid <= info_pid;
    end
*/
    assign rx_pkt_valid = pkt_release;
  /*  assign rx_pid       = pkt_release  ? head_pid :
                          verdict_done ? info_pid : last_pid;*/   // TX side reads it with tx_pid_valid / tx_ack
    assign rx_ep_num    = pkt_release ? head_ep      : out_ep;

    //--------------------------------------------------------------------------
    // Payload stream to block 10, one byte per clock, starts the cycle after rx_pkt_valid
    //--------------------------------------------------------------------------
    assign stream_start = pkt_release & head_is_data & ~head_is_setup & (head_len != 11'd0);
    assign ring_rd_en   = stream_start | stream_busy;
    assign ring_rd_addr = stream_start ? head_start : stream_ptr;

    // memory read register: no reset (output is gated with payload_valid_q below)
    always_ff @(posedge clk) begin
        if (ring_rd_en) payload_q <= payload_ring[ring_rd_addr];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stream_busy     <= 1'b0;
            stream_ptr      <= '0;
            stream_rem      <= 11'd0;
            payload_valid_q <= 1'b0;
            payload_last_q  <= 1'b0;
        end else begin
            payload_valid_q <= ring_rd_en;
            // last byte: the only byte of a 1-byte payload, or the read with stream_rem == 1
            payload_last_q  <= ring_rd_en & (stream_start ? (head_len == 11'd1) : (stream_rem == 11'd1));
            if (stream_start) begin
                stream_ptr  <= head_start + 1'b1;
                stream_rem  <= head_len - 11'd1;
                stream_busy <= (head_len > 11'd1);
            end else if (stream_busy) begin
                stream_ptr  <= stream_ptr + 1'b1;
                stream_rem  <= stream_rem - 11'd1;
                if (stream_rem == 11'd1) stream_busy <= 1'b0;
            end
        end
    end

    // FIX: payload_q is an un-reset memory register, so it is X until the first
    // ring read. Force the output to 0 whenever it is not valid.
    assign rx_payload       = payload_valid_q ? payload_q : 8'h00;
    assign rx_payload_valid = payload_valid_q;
    assign rx_payload_last  = payload_last_q;

    //--------------------------------------------------------------------------
    // SETUP data to the device: 8 bytes, starting the cycle after DONE
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            setup_running <= 1'b0;
            setup_idx     <= 3'd0;
        end else begin
            if (setup_start) begin
                setup_running <= 1'b1;
                setup_idx     <= 3'd0;
            end else if (setup_running) begin
                setup_idx <= setup_idx + 3'd1;
                if (setup_idx == 3'd7) setup_running <= 1'b0;
            end
        end
    end

    // FIX: setup_reg is an un-reset memory, X until a SETUP packet fills it.
    // Force the output to 0 whenever no SETUP stream is running.
    assign setup_valid = setup_running;
    assign setup_last  = setup_running & (setup_idx == 3'd7);
    assign setup_data  = setup_running ? setup_reg[setup_idx] : 8'h00;

endmodule
