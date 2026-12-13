
`timescale 1ns/1ps
module usb_pl_top;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    import usb_pl_test_pkg::*;

    //==========================================================
    // CLOCK AND RESET
    //==========================================================

    logic clk;
    logic rst_n;

    // Protocol-layer clock: 60 MHz = UTMI 8-bit interface (period 16.667 ns).
    // If you change it, change the *_TURNAROUND_* parameters below and run with
    // +SB_CLK_MHZ=<new value> so that the scoreboard and sequences follow.
    localparam real CLK_MHZ = 60.0;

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

        // Turnaround window in clocks, from rx_eop to the first tx byte, for a 60 MHz clock.
        // USB 2.0 7.1.18: LS/FS 2 .. 6.5 bit times, HS 8 .. 192 bit times
        //   bit time = 666.7 ns (LS), 83.3 ns (FS), 2.083 ns (HS);  clock = 16.667 ns
        //   LS 80 .. 260,  FS 10 .. 32,  HS 1 .. 24
        // Full-Speed turnaround timing
        .FS_TURNAROUND_MIN   (32'd10),
        .FS_TURNAROUND_MAX   (32'd32),

        // Low-Speed turnaround timing
        .LS_TURNAROUND_MIN   (32'd80),
        .LS_TURNAROUND_MAX   (32'd260),

        // High-Speed turnaround timing
        .HS_TURNAROUND_MIN   (32'd1),
        .HS_TURNAROUND_MAX   (32'd24)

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

    // Default speed: Full Speed (01)
    initial begin
        phy_if_i.speed = 2'b01;
    end

    // PHY is modelled as ready to accept every DUT TX byte in this baseline.
    initial phy_if_i.tx_byte_ready = 1'b1;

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

