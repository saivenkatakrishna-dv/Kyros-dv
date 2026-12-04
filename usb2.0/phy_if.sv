
`timescale 1ns/1ps

interface phy_if (
    input logic clk,
    input logic rst_n
);

    //==========================================================
    // PHY CONFIGURATION
    //==========================================================

    logic [1:0] speed;

    //==========================================================
    // PHY -> PROTOCOL LAYER (RX INTERFACE)
    //==========================================================

    logic       rx_active;
    logic       rx_sop;
    logic       rx_eop;
    logic [7:0] rx_byte;
    logic       rx_byte_valid;

    // PHY receive error indicators
    logic       rx_stuff_error;
    logic       rx_sync_error;
    logic       rx_align_error;
    logic       rx_line_error;

    //==========================================================
    // PROTOCOL LAYER -> PHY (TX INTERFACE)
    //==========================================================

    logic [7:0] tx_byte;
    logic       tx_byte_valid;
    logic       tx_byte_sop;
    logic       tx_byte_eop;

    //==========================================================
    // CLOCKING BLOCK: PHY DRIVER
    // Drives host-to-device traffic into the DUT
    //==========================================================

    clocking drv_cb @(posedge clk);
        default input #1 output #0;

        output speed;

        output rx_active;
        output rx_sop;
        output rx_eop;
        output rx_byte;
        output rx_byte_valid;

        output rx_stuff_error;
        output rx_sync_error;
        output rx_align_error;
        output rx_line_error;

        input tx_byte;
        input tx_byte_valid;
        input tx_byte_sop;
        input tx_byte_eop;

    endclocking

    //==========================================================
    // CLOCKING BLOCK: PHY MONITOR
    // Observes both receive and transmit traffic
    //==========================================================

    clocking mon_cb @(posedge clk);
        default input #1;

        input speed;

        input rx_active;
        input rx_sop;
        input rx_eop;
        input rx_byte;
        input rx_byte_valid;

        input rx_stuff_error;
        input rx_sync_error;
        input rx_align_error;
        input rx_line_error;

        input tx_byte;
        input tx_byte_valid;
        input tx_byte_sop;
        input tx_byte_eop;

    endclocking

    //==========================================================
    // MODPORT: DUT
    // Directions are from the DUT's perspective
    //==========================================================

    modport DUT (
        input clk,
        input rst_n,

        input speed,

        input rx_active,
        input rx_sop,
        input rx_eop,
        input rx_byte,
        input rx_byte_valid,

        input rx_stuff_error,
        input rx_sync_error,
        input rx_align_error,
        input rx_line_error,

        output tx_byte,
        output tx_byte_valid,
        output tx_byte_sop,
        output tx_byte_eop
    );

    //==========================================================
    // MODPORT: PHY DRIVER
    //==========================================================

    modport PHY_DRIVER (
        clocking drv_cb,
        input clk,
        input rst_n
    );

    //==========================================================
    // MODPORT: PHY MONITOR
    //==========================================================

    modport PHY_MONITOR (
        clocking mon_cb,
        input clk,
        input rst_n
    );

endinterface

