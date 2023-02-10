//==============================================================================
// usb2_dev_rx_pl.sv  -  TOP
//
// USB 2.0 / eUSB2V2 device RX protocol layer, built from two blocks:
//
//   u_fsm_err  (usb2_rx_fsm_err.sv)  byte intake, receive FSM, CRC / length / PID
//                                    checks, error calculation, packet verdict,
//                                    token context, turn-around timers
//   u_buffer   (usb2_rx_buffer.sv)   payload ring, descriptor FIFO, output
//                                    registers, SETUP data path
//
// The top only wires them together; ports and parameters are the same as the
// previous single-module version. Block 10 (endpoint RX buffer) is outside.
//
// Wiring between the two blocks
//   fsm_err -> buffer  : in_byte, payload_byte_take, payload_push, payload_cnt,
//                        pkt_err_any, ctx_is_setup, pkt_drop, data_commit,
//                        setup_start, verdict_done, pkt_deliver, info_*
//   buffer  -> fsm_err : ring_full, desc_full
//
// Compile order: usb2_rx_buffer.sv, usb2_rx_fsm_err.sv, usb2_dev_rx_pl.sv
//==============================================================================
/*module rx_protocol_top #(
    parameter int LIM_LS  = 1320,  // turn-around limits, eop to sop, in clk cycles (60 MHz)
    parameter int LIM_FS  = 165,
    parameter int LIM_HS  = 102,
    parameter int LIM_HSX = 60,    // speed = 11 (eUSB2V2), TTIMEOUT = 1 us
    parameter int DESC_AW = 2      // descriptor FIFO depth = 2**DESC_AW packets
) (
    input  logic        clk,
    input  logic        rst_n,           // asynchronous, active low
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
    input  logic        line_err,        // PHY line error


    // ---- to block 10 (and TX side for rx_pid)
    output logic        bt_pid_valid,    // 1 clk, one cycle after rx_byte (PID byte): PID check good
   // output logic        rx_pkt_valid,
    output logic [3:0]  rx_pid,
    output logic [3:0]  rx_ep_num,
    output logic [6:0]  rx_addr,
    output logic [7:0]  rx_payload,      // committed payload, one byte per clock
    output logic        rx_payload_valid,
    output logic        rx_payload_last, // with rx_payload_valid: last payload byte of the packet

    // ---- to TX side (valid in the DONE cycle)
    output logic        tx_pid_valid,
    output logic        tx_ack,
    output logic        tx_err,

    // ---- error reporting
    output logic [9:0]  rx_err_flags,    // 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop,
                                         // 8 line_err, 9 timeout_err (host ACK / data did not arrive in time)

    // ---- SOF
    output logic        rx_sof_valid,

    // ---- SETUP data to device
    output logic [7:0]  setup_data,
    output logic        setup_valid,
    output logic        setup_last
);

    // fsm_err -> buffer
    logic [7:0]  in_byte;
    logic        payload_byte_take, payload_push;
    logic [10:0] payload_cnt;
    logic        pkt_err_any, ctx_is_setup;
    logic        pkt_drop, data_commit, setup_start;
    logic        verdict_done, pkt_deliver;
    logic [3:0]  info_pid, info_ep;
    logic [6:0]  info_addr;
    logic        info_is_data, info_is_setup;
    logic [10:0] info_len;

    // buffer -> fsm_err
    logic        ring_full, desc_full;
 //logic        rx_pkt_valid;

    // Single verdict output rx_pkt_valid = "a packet is released to block 10 / TX": the
    // pulse that comes from the descriptor FIFO, together with rx_pid / rx_ep_num /
    // rx_addr and the payload stream that belong to that packet. Failed and ignored
    // packets are never released, so they raise no rx_pkt_valid:
    //   - error  -> reported by tx_err (valid in DONE) and rx_err_flags
    //   - ignore -> nothing is sent to block 10 or TX (no handshake, no payload)
    //--------------------------------------------------------------------------
    // Block 1: FSM + error calculation
    //--------------------------------------------------------------------------
    usb2_rx_fsm_err #(
        .LIM_LS (LIM_LS),
        .LIM_FS (LIM_FS),
        .LIM_HS (LIM_HS),
        .LIM_HSX(LIM_HSX)
    ) u_fsm_err (
        .clk               (clk),
        .rst_n             (rst_n),
        .speed             (speed),
        .rsp_expected      (rsp_expected),

        .sop               (sop),
        .eop               (eop),
        .rx_active         (rx_active),
        .rx_byte           (rx_byte),
        .rx_byte_valid     (rx_byte_valid),
        .stuff_err         (stuff_err),
        .sync_err          (sync_err),
        .align_err         (align_err),
        .line_err          (line_err),


        .ring_full         (ring_full),
        .desc_full         (desc_full),

        .in_byte           (in_byte),
        .payload_byte_take (payload_byte_take),
        .payload_push      (payload_push),
        .payload_cnt       (payload_cnt),
        .pkt_err_any       (pkt_err_any),
        .ctx_is_setup      (ctx_is_setup),
        .pkt_drop          (pkt_drop),
        .data_commit       (data_commit),
        .setup_start       (setup_start),

        .verdict_done      (verdict_done),
        .pkt_deliver       (pkt_deliver),
        .info_pid          (info_pid),
        .info_addr         (info_addr),
        .info_ep           (info_ep),
        .info_is_data      (info_is_data),
        .info_is_setup     (info_is_setup),
        .info_len          (info_len),

        .bt_pid_valid      (bt_pid_valid),
        .tx_pid_valid      (tx_pid_valid),
        .tx_ack            (tx_ack),
        .tx_err            (tx_err),

        .rx_err_flags      (rx_err_flags),

        .rx_sof_valid      (rx_sof_valid)
    );

    //--------------------------------------------------------------------------
    // Block 2: buffer
    //--------------------------------------------------------------------------
    usb2_rx_buffer #(
        .DESC_AW(DESC_AW)
    ) u_buffer (
        .clk               (clk),
        .rst_n             (rst_n),

        .in_byte           (in_byte),
        .payload_byte_take (payload_byte_take),
        .payload_push      (payload_push),
        .payload_cnt       (payload_cnt),
        .pkt_err_any       (pkt_err_any),
        .ctx_is_setup      (ctx_is_setup),
        .pkt_drop          (pkt_drop),
        .data_commit       (data_commit),
        .setup_start       (setup_start),

        .verdict_done      (verdict_done),
        .pkt_deliver       (pkt_deliver),
        .info_pid          (info_pid),
        .info_addr         (info_addr),
        .info_ep           (info_ep),
        .info_is_data      (info_is_data),
        .info_is_setup     (info_is_setup),
        .info_len          (info_len),

        .ring_full         (ring_full),
        .desc_full         (desc_full),

      //  .rx_pkt_valid      (rx_pkt_valid),
        .rx_pid            (rx_pid),
        .rx_ep_num         (rx_ep_num),
        .rx_addr           (rx_addr),
        .rx_payload        (rx_payload),
        .rx_payload_valid  (rx_payload_valid),
        .rx_payload_last   (rx_payload_last),

        .setup_data        (setup_data),
        .setup_valid       (setup_valid),
        .setup_last        (setup_last)
    );

endmodule*/



//==============================================================================
// usb2_dev_rx_pl.sv  -  TOP
//
// USB 2.0 / eUSB2V2 device RX protocol layer, built from two blocks:
//
//   u_fsm_err  (usb2_rx_fsm_err.sv)  byte intake, receive FSM, CRC / length / PID
//                                    checks, error calculation, packet verdict,
//                                    token context, turn-around timers
//   u_buffer   (usb2_rx_buffer.sv)   payload ring, descriptor FIFO, output
//                                    registers, SETUP data path
//
// The top only wires them together; the token address is
// checked inside the FSM against set_address, so there is no rx_addr output.
// Block 10 (endpoint RX buffer) is outside.
//
// Wiring between the two blocks
//   fsm_err -> buffer  : in_byte, payload_byte_take, payload_push, payload_cnt,
//                        pkt_err_any, ctx_is_setup, pkt_drop, data_commit,
//                        setup_start, verdict_done, pkt_deliver, info_*
//   buffer  -> fsm_err : ring_full, desc_full
//
// Compile order: usb2_rx_buffer.sv, usb2_rx_fsm_err.sv, usb2_dev_rx_pl.sv
//==============================================================================
module rx_protocol_top #(
    parameter int LIM_LS  = 1320,  // turn-around limits, eop to sop, in clk cycles (60 MHz)
    parameter int LIM_FS  = 165,
    parameter int LIM_HS  = 102,
    parameter int LIM_HSX = 60,    // speed = 11 (eUSB2V2), TTIMEOUT = 1 us
    parameter int DESC_AW = 2      // descriptor FIFO depth = 2**DESC_AW packets
) (
    input  logic        clk,
    input  logic        rst_n,           // asynchronous, active low
    input  logic [1:0]  speed,           // 00 low, 01 full, 10 high, 11 eUSB2V2 HSx
    input  logic [6:0]  set_address,     // current USB device address
    input  logic        set_addr_valid,  // set_address is programmed and valid
    input  logic [15:0] endpoint_enable,    // per-endpoint enable
    input  logic        ep_space_available, // RX space available for this data packet
    input  logic [1:0]  ep_type,          // type of the current OUT endpoint: 00 ctrl, 01 iso, 10 bulk, 11 intr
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
    input  logic        line_err,        // PHY line error


    // ---- to block 10 (and TX side for rx_pid)
    output logic        bt_pid_valid,    // 1 clk, one cycle after rx_byte (PID byte): PID check good
   // output logic        rx_pkt_valid,
    output logic [3:0]  rx_pid,
    output logic [3:0]  rx_ep_num,
    output logic [7:0]  rx_payload,      // committed payload, one byte per clock
    output logic        rx_payload_valid,
    output logic        rx_payload_last, // with rx_payload_valid: last payload byte of the packet

    // ---- to TX side (valid in the DONE cycle)
    output logic        tx_pid_valid,
    output logic        tx_ack,
    output logic        tx_err,

    // ---- error reporting
    output logic [11:0] rx_err_flags,    // 0 sync, 1 pid, 2 crc5, 3 crc16, 4 stuff, 5 len, 6 align, 7 false eop,
                                         // 8 line_err, 9 timeout (DATA after OUT/SETUP), 10 address mismatch, 11 endpoint disabled

    // ---- SOF
    output logic        rx_sof_valid,

    // ---- SETUP data to device
    output logic [7:0]  setup_data,
    output logic        setup_valid,
    output logic        setup_last
);

    // fsm_err -> buffer
    logic [7:0]  in_byte;
    logic        payload_byte_take, payload_push;
    logic [10:0] payload_cnt;
    logic        pkt_err_any, ctx_is_setup;
    logic        pkt_drop, data_commit, setup_start;
    logic        verdict_done, pkt_deliver;
    logic [3:0]  info_pid, info_ep;
    logic        info_is_data, info_is_setup;
    logic [10:0] info_len;

    // buffer -> fsm_err
    logic        ring_full, desc_full;
 //logic        rx_pkt_valid;

    // Single verdict output rx_pkt_valid = "a packet is released to block 10 / TX": the
    // pulse that comes from the descriptor FIFO, together with rx_pid / rx_ep_num
    // and the payload stream that belong to that packet. Failed and ignored
    // packets are never released, so they raise no rx_pkt_valid:
    //   - error  -> reported by tx_err (valid in DONE) and rx_err_flags
    //   - ignore -> nothing is sent to block 10 or TX (no handshake, no payload)
    //--------------------------------------------------------------------------
    // Block 1: FSM + error calculation
    //--------------------------------------------------------------------------
    usb2_rx_fsm_err #(
        .LIM_LS (LIM_LS),
        .LIM_FS (LIM_FS),
        .LIM_HS (LIM_HS),
        .LIM_HSX(LIM_HSX)
    ) u_fsm_err (
        .clk               (clk),
        .rst_n             (rst_n),
        .speed             (speed),
        .set_address       (set_address),
        .set_addr_valid    (set_addr_valid),
        .endpoint_enable   (endpoint_enable),
        .ep_space_available(ep_space_available),
        .ep_type           (ep_type),
        .rsp_expected      (rsp_expected),

        .sop               (sop),
        .eop               (eop),
        .rx_active         (rx_active),
        .rx_byte           (rx_byte),
        .rx_byte_valid     (rx_byte_valid),
        .stuff_err         (stuff_err),
        .sync_err          (sync_err),
        .align_err         (align_err),
        .line_err          (line_err),


        .ring_full         (ring_full),
        .desc_full         (desc_full),

        .in_byte           (in_byte),
        .payload_byte_take (payload_byte_take),
        .payload_push      (payload_push),
        .payload_cnt       (payload_cnt),
        .pkt_err_any       (pkt_err_any),
        .ctx_is_setup      (ctx_is_setup),
        .pkt_drop          (pkt_drop),
        .data_commit       (data_commit),
        .setup_start       (setup_start),

        .verdict_done      (verdict_done),
        .pkt_deliver       (pkt_deliver),
        .info_pid          (rx_pid),
        .info_ep           (info_ep),
        .info_is_data      (info_is_data),
        .info_is_setup     (info_is_setup),
        .info_len          (info_len),

        .bt_pid_valid      (bt_pid_valid),
        .tx_pid_valid      (tx_pid_valid),
        .tx_ack            (tx_ack),
        .tx_err            (tx_err),

        .rx_err_flags      (rx_err_flags),

        .rx_sof_valid      (rx_sof_valid)
    );

    //--------------------------------------------------------------------------
    // Block 2: buffer
    //--------------------------------------------------------------------------
    usb2_rx_buffer #(
        .DESC_AW(DESC_AW)
    ) u_buffer (
        .clk               (clk),
        .rst_n             (rst_n),

        .in_byte           (in_byte),
        .payload_byte_take (payload_byte_take),
        .payload_push      (payload_push),
        .payload_cnt       (payload_cnt),
        .pkt_err_any       (pkt_err_any),
        .ctx_is_setup      (ctx_is_setup),
        .pkt_drop          (pkt_drop),
        .data_commit       (data_commit),
        .setup_start       (setup_start),

        .verdict_done      (verdict_done),
        .pkt_deliver       (pkt_deliver),
       // .info_pid          (info_pid),
        .info_ep           (info_ep),
        .info_is_data      (info_is_data),
        .info_is_setup     (info_is_setup),
        .info_len          (info_len),

        .ring_full         (ring_full),
        .desc_full         (desc_full),

      //  .rx_pkt_valid      (rx_pkt_valid),
      //  .rx_pid            (rx_pid),
        .rx_ep_num         (rx_ep_num),
        .rx_payload        (rx_payload),
        .rx_payload_valid  (rx_payload_valid),
        .rx_payload_last   (rx_payload_last),

        .setup_data        (setup_data),
        .setup_valid       (setup_valid),
        .setup_last        (setup_last)
    );

endmodule
