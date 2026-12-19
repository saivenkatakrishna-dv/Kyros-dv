
`timescale 1ns/1ps
// CLK_MHZ is the protocol-layer clock.  60 MHz = UTMI 8-bit.  Change it from the command line with
//   xrun ... -defparam usb_pl_top.CLK_MHZ=100.0
// and everything follows: the clock itself, the DUT turnaround parameters, the PHY byte pacing,
// the sequences (phy_if.clk_mhz) and the scoreboard.
module usb_pl_top #(parameter real CLK_MHZ = 60.0);

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    import usb_pl_test_pkg::*;

    //==========================================================
    // CLOCK AND RESET
    //==========================================================

    logic clk;
    logic rst_n;

    // ------------------------------------------------------------------------------------------
    // Everything that depends on the clock is derived from CLK_MHZ and the USB 2.0 bit times.
    //   bit time: LS 666.7 ns, FS 83.3 ns, HS 2.083 ns
    // ------------------------------------------------------------------------------------------
    localparam real BIT_NS_LS = 1000.0 / 1.5;
    localparam real BIT_NS_FS = 1000.0 / 12.0;
    localparam real BIT_NS_HS = 1000.0 / 480.0;

    // clocks for 'bt' bit times; minimum rounds up, maximum rounds down
    function automatic int unsigned clk_ceil (input real bit_ns, input real bt);
        return int'($ceil (bt * bit_ns * CLK_MHZ / 1000.0 - 0.05));
    endfunction
    function automatic int unsigned clk_floor(input real bit_ns, input real bt);
        return int'($floor(bt * bit_ns * CLK_MHZ / 1000.0 + 0.05));
    endfunction

    // Device response window, clocks from rx_eop to the first tx byte (USB 2.0 7.1.18):
    //   LS/FS 2 .. 6.5 bit times,  HS 8 .. 192 bit times      (60 MHz: LS 80..260, FS 10..32, HS 1..24)
    localparam int unsigned LS_TA_MIN = clk_ceil (BIT_NS_LS, 2.0);
    localparam int unsigned LS_TA_MAX = clk_floor(BIT_NS_LS, 6.5);
    localparam int unsigned FS_TA_MIN = clk_ceil (BIT_NS_FS, 2.0);
    localparam int unsigned FS_TA_MAX = clk_floor(BIT_NS_FS, 6.5);
    localparam int unsigned HS_TA_MIN = clk_ceil (BIT_NS_HS, 8.0);
    localparam int unsigned HS_TA_MAX = clk_floor(BIT_NS_HS, 192.0);

    initial begin
        clk = 1'b0;
        forever #(500.0 / CLK_MHZ) clk = ~clk;
    end

    initial begin
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
    end


    //==========================================================
    // PHY AND ENDPOINT INTERFACES
    //==========================================================

    phy_if phy_if_i (
        .clk   (clk),
        .rst_n (rst_n)
    );

    ep_if ep_if_i (
        .clk   (clk),
        .rst_n (rst_n)
    );


    //==========================================================
    // DUT INSTANTIATION
    //==========================================================

    protocol_layer_top #(

        .COUNTER_WIDTH       (32),

        // Turnaround windows (clocks) derived above from CLK_MHZ and the USB 2.0 bit times
        // Full-Speed turnaround timing
        .FS_TURNAROUND_MIN   (FS_TA_MIN),
        .FS_TURNAROUND_MAX   (FS_TA_MAX),

        // Low-Speed turnaround timing
        .LS_TURNAROUND_MIN   (LS_TA_MIN),
        .LS_TURNAROUND_MAX   (LS_TA_MAX),

        // High-Speed turnaround timing
        .HS_TURNAROUND_MIN   (HS_TA_MIN),
        .HS_TURNAROUND_MAX   (HS_TA_MAX)

    ) dut (

        // Clock and reset
        .clk                    (clk),
        .rst_n                  (rst_n),

        // USB speed
        .speed                  (phy_if_i.speed),

        //======================================================
        // ENDPOINT MODEL -> DUT
        //======================================================

        .transaction_type       (ep_if_i.transaction_type),

        .endpoint_stalled       (ep_if_i.endpoint_stalled),

        .payload_in             (ep_if_i.payload_in),
        .payload_in_valid       (ep_if_i.payload_in_valid),
        .payload_in_last        (ep_if_i.payload_in_last),

        .endpoint_space_available
                                (ep_if_i.endpoint_space_available),

        .endpoint_data_available
                                (ep_if_i.endpoint_data_available),

        .transaction_per_frame  (ep_if_i.transaction_per_frame),

        .endpoint_nyet          (ep_if_i.endpoint_nyet),

        .send_zlp               (ep_if_i.send_zlp),

        .endpoint_underrun      (ep_if_i.endpoint_underrun),

        .device_address         (ep_if_i.device_address),
        .device_addr_valid      (ep_if_i.device_addr_valid),

        .endpoint_toggle_clr    (ep_if_i.endpoint_toggle_clr),
        .endpoint_enable        (ep_if_i.endpoint_enable),

        //======================================================
        // DUT -> ENDPOINT MODEL
        //======================================================

        .payload_request        (ep_if_i.payload_request),
        .payload_ready          (ep_if_i.payload_ready),

        .endpoint_address       (ep_if_i.endpoint_address),
        .in_transaction_ack_valid
                                (ep_if_i.in_transaction_ack_valid),

        .payload_out            (ep_if_i.payload_out),
        .payload_out_last       (ep_if_i.payload_out_last),
        .payload_out_valid      (ep_if_i.payload_out_valid),

        .setup_data             (ep_if_i.setup_data),
        .setup_valid            (ep_if_i.setup_valid),
        .setup_last             (ep_if_i.setup_last),

        //======================================================
        // PHY -> DUT (RECEIVE)
        //======================================================

        .rx_active              (phy_if_i.rx_active),
        .rx_sop                 (phy_if_i.rx_sop),
        .rx_eop                 (phy_if_i.rx_eop),

        .rx_byte                (phy_if_i.rx_byte),
        .rx_byte_valid          (phy_if_i.rx_byte_valid),

        .rx_stuff_error         (phy_if_i.rx_stuff_error),
        .rx_sync_error          (phy_if_i.rx_sync_error),
        .rx_align_error         (phy_if_i.rx_align_error),
        .rx_line_error          (phy_if_i.rx_line_error),

        //======================================================
        // DUT -> PHY (TRANSMIT)
        //======================================================

        .tx_byte                (phy_if_i.tx_byte),
        .tx_byte_valid          (phy_if_i.tx_byte_valid),
        .tx_byte_sop            (phy_if_i.tx_byte_sop),
        .tx_byte_eop            (phy_if_i.tx_byte_eop),
        .tx_byte_ready          (phy_if_i.tx_byte_ready),
        .force_bitstuff_err     (phy_if_i.force_bitstuff_err)

    );


    //==========================================================
    // INTERNAL DUT SIGNAL PROBES
    //==========================================================

    // RX packet-valid indication
    // These two are NOT ports of protocol_layer_top; they are internal RTL nets.
    // If the RTL renames them, change only these two macros (or pass
    // +define+USB_DUT_RX_PKT_VALID=... +define+USB_DUT_RX_PID=... to xrun).
`ifndef USB_DUT_RX_PKT_VALID
  `define USB_DUT_RX_PKT_VALID dut.tx_pid_valid   // rx_top "packet PID decoded" pulse (old rx_pkt_valid no longer exists)
`endif
`ifndef USB_DUT_RX_PID
  `define USB_DUT_RX_PID       dut.pid_in
`endif

    assign ep_if_i.rx_pkt_valid = `USB_DUT_RX_PKT_VALID;

    // Decoded packet PID
    assign ep_if_i.rx_pid       = `USB_DUT_RX_PID;

    // pid_out / pid_valid / ep_q_ok were removed from protocol_layer_top; rx_pid and rx_pkt_valid stay hierarchical probes.



    //==========================================================
    // INTERFACE CONFIGURATION
    //==========================================================

    // Speed mode: +SPEED=ls | fs | hs  (or 0 | 1 | 2).  Default full speed.
    initial begin
        string sp;
        phy_if_i.speed = 2'b01;
        if ($value$plusargs("SPEED=%s", sp)) begin
            case (sp)
                "ls", "LS", "0": phy_if_i.speed = 2'b00;
                "fs", "FS", "1": phy_if_i.speed = 2'b01;
                "hs", "HS", "2": phy_if_i.speed = 2'b10;
                default: $display("usb_pl_top: unknown +SPEED=%s (ls|fs|hs), using full speed", sp);
            endcase
        end
    end

    // Clock frequency for the testbench (sequences and scoreboard read it from the interface).
    initial phy_if_i.clk_mhz = CLK_MHZ;

    // PHY TX model.  A real PHY takes one byte per byte time (8 bit times): LS 320 clocks, FS 40 clocks, HS 1 clock
    // at 60 MHz.  tx_byte_ready is low for the rest of the byte period after each accepted byte.
    //   +PHY_BYTE_PACING=0  ->  always ready (old behaviour)
    bit pace_en = 1'b1;
    initial void'($value$plusargs("PHY_BYTE_PACING=%d", pace_en));

    function automatic int unsigned byte_period(input logic [1:0] spd);
        real bit_ns;
        int unsigned n;
        case (spd)
            2'b00:   bit_ns = BIT_NS_LS;
            2'b10:   bit_ns = BIT_NS_HS;
            default: bit_ns = BIT_NS_FS;
        endcase
        n = int'($floor(8.0 * bit_ns * CLK_MHZ / 1000.0 + 0.5));
        if (!pace_en || n < 1) n = 1;
        return n;
    endfunction

    // +TX_STALL_MAX=n : the PHY also holds tx_byte_ready low for 0 .. n extra clocks (random) after every accepted byte,
    // like a PHY that needs extra time for stuffed bits.  A sequence can change phy_if.tx_stall_max during the run.
    initial begin
        int unsigned st;
        phy_if_i.tx_stall_max = 0;
        if ($value$plusargs("TX_STALL_MAX=%d", st)) phy_if_i.tx_stall_max = st;
    end

    int unsigned rdy_cnt;
    int unsigned rdy_low;
    always @(posedge clk) begin
        if (!rst_n) begin
            phy_if_i.tx_byte_ready <= 1'b1;
            rdy_cnt                <= 0;
        end
        else if (phy_if_i.tx_byte_valid && phy_if_i.tx_byte_ready) begin
            // byte accepted: not ready for the rest of the byte time (period - 1 clocks) plus the random extra stall
            rdy_low = byte_period(phy_if_i.speed) - 1;
            if (phy_if_i.tx_stall_max != 0) rdy_low = rdy_low + $urandom_range(phy_if_i.tx_stall_max, 0);
            if (rdy_low != 0) begin
                phy_if_i.tx_byte_ready <= 1'b0;
                rdy_cnt                <= rdy_low - 1;
            end
        end
        else if (!phy_if_i.tx_byte_ready) begin
            if (rdy_cnt == 0) phy_if_i.tx_byte_ready <= 1'b1;
            else              rdy_cnt <= rdy_cnt - 1;
        end
    end

    // Keep endpoint model speed synchronized with DUT speed
    assign ep_if_i.speed = phy_if_i.speed;


    //==========================================================
    // UVM CONFIGURATION AND TEST START
    //==========================================================

    initial begin

        uvm_config_db#(virtual phy_if)::set(
            null,
            "*",
            "vif",
            phy_if_i
        );

        uvm_config_db#(virtual ep_if)::set(
            null,
            "*",
            "vif",
            ep_if_i
        );

        run_test("ctrl_in_basic_test");

    end

    initial begin
        $shm_open("protocol_layer.shm");
        $shm_probe("ACTMF");
        
    end


endmodule

