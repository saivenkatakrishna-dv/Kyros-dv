`timescale 1ns/1ps

interface phy_if(input logic clk, input logic rst_n);
  logic [1:0] speed;
  real        clk_mhz = 0.0;   // protocol-layer clock in MHz, set by usb_pl_top (sequences and scoreboard derive their timing from it)

  // PHY -> protocol layer RX path (host-to-device)
  // rx_active: high from SOP to EOP and ONE MORE clock after the EOP cycle.
  logic       rx_active;
  logic       rx_sop;
  logic       rx_eop;
  logic [7:0] rx_byte;
  logic       rx_byte_valid;
  logic       rx_stuff_error;
  logic       rx_sync_error;
  logic       rx_align_error;
  logic       rx_line_error;

  // PHY -> protocol layer TX flow control and protocol layer -> PHY data
  // The testbench models a PHY that is always ready by default. usb_pl_top
  // drives tx_byte_ready high; a dedicated backpressure test may override it.
  logic       tx_byte_ready;
  logic [7:0] tx_byte;
  logic       tx_byte_valid;
  logic       tx_byte_sop;
  logic       tx_byte_eop;
  int unsigned tx_stall_max = 0;   // testbench PHY: tx_byte_ready is held low for up to this many extra clocks after each accepted byte (+TX_STALL_MAX=n, or set by a sequence)
  logic       force_bitstuff_err;   // DUT -> PHY: force a bit-stuff violation on underrun (LS/FS)

  clocking drv_cb @(posedge clk);
    default input #1 output #0;
    output rx_active, rx_sop, rx_eop, rx_byte, rx_byte_valid;
    output rx_stuff_error, rx_sync_error, rx_align_error, rx_line_error;
    input tx_byte, tx_byte_valid, tx_byte_sop, tx_byte_eop, tx_byte_ready, force_bitstuff_err;
  endclocking

  clocking mon_cb @(posedge clk);
    default input #1;
    input speed;
    input rx_active, rx_sop, rx_eop, rx_byte, rx_byte_valid;
    input rx_stuff_error, rx_sync_error, rx_align_error, rx_line_error;
    input tx_byte_ready, tx_byte, tx_byte_valid, tx_byte_sop, tx_byte_eop, force_bitstuff_err;
  endclocking

  modport DUT (
    input clk, rst_n, speed,
    input rx_active, rx_sop, rx_eop, rx_byte, rx_byte_valid,
    input rx_stuff_error, rx_sync_error, rx_align_error, rx_line_error,
    input tx_byte_ready,
    output tx_byte, tx_byte_valid, tx_byte_sop, tx_byte_eop, force_bitstuff_err
  );
  modport PHY_DRIVER (clocking drv_cb, input clk, rst_n);
  modport PHY_MONITOR (clocking mon_cb, input clk, rst_n);
endinterface
