`timescale 1ns/1ps

// Function-side interface matching the current protocol_layer_top ports.
interface ep_if(input logic clk, input logic rst_n);
  // Endpoint model -> DUT
  logic [1:0] transaction_type; // TX_TOP encoding: CTRL=00, BULK=01, INT=10, ISO=11
  logic       endpoint_stalled;
  logic [7:0] payload_in;
  logic       payload_in_valid;
  logic       payload_in_last;
  logic       endpoint_space_available;
  logic       endpoint_data_available;
  logic [1:0] transaction_per_frame;
  logic       endpoint_nyet;
  logic       send_zlp;
  logic       endpoint_underrun;
  logic [6:0] device_address;        // INPUT of the DUT (driven by ep_model)
  logic       device_addr_valid;
  logic [15:0] endpoint_toggle_clr;  // 1-clock pulse per endpoint, CLEAR_FEATURE(ENDPOINT_HALT)
  logic [15:0] endpoint_enable;      // bit n = endpoint n enabled

  // DUT -> endpoint model
  logic       payload_request;
  logic       payload_ready;
  logic [3:0] endpoint_address;
  logic       in_transaction_ack_valid;   // IN transaction completed successfully
  logic [7:0] payload_out;
  logic       payload_out_last;
  logic       payload_out_valid;
  logic [7:0] setup_data;
  logic       setup_valid;
  logic       setup_last;

  // Shared configuration
  logic [1:0] speed;

  // Testbench probes of internal RX descriptor signals. These are not
  // protocol_layer_top ports; usb_pl_top connects them hierarchically.
  logic       rx_pkt_valid;
  logic [3:0] rx_pid;

  // Optional early token probes; used only when use_query_probe is enabled.
  logic [3:0] q_ep;
  logic [3:0] q_pid;

  clocking mon_cb @(posedge clk);
    default input #1step;
    input transaction_type, endpoint_stalled;
    input payload_in, payload_in_valid, payload_in_last;
    input endpoint_space_available, endpoint_data_available;
    input transaction_per_frame, endpoint_nyet, send_zlp, endpoint_underrun;
    input device_address, device_addr_valid;
    input endpoint_toggle_clr, endpoint_enable;
    input payload_request, payload_ready;
    input endpoint_address, in_transaction_ack_valid;
    input payload_out, payload_out_last, payload_out_valid;
    input setup_data, setup_valid, setup_last;
    input speed, rx_pkt_valid, rx_pid, q_ep, q_pid;
  endclocking

  modport mon_mp (clocking mon_cb, input clk, rst_n);
endinterface
