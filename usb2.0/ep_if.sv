`timescale 1ns/1ps

// ep_if : function-side (endpoint top / device framework) interface of protocol_layer_top.
// Port names are the exact ones of the RTL top.  Direction is from the ep_model's side.
interface ep_if (input logic clk, input logic rst_n);

  // ---------- driven by ep_model  (DUT inputs) ----------
  logic [1:0] transaction_type;          // shared DUT net; encoding selected by ep_model.use_tx_tt_enc
  logic       endpoint_stalled;
  logic [7:0] payload_in;
  logic       payload_in_valid;
  logic       payload_in_last;
  logic       endpoint_space_available;
  logic       endpoint_data_available;
  logic [1:0] transaction_per_frame;
  logic       endpoint_nyet;
  logic       send_zlp;
  logic       ep_q_ok;

  // ---------- driven by the DUT (sampled by ep_model) ----------
  logic       payload_request;
  logic       payload_ready;
  logic [3:0] endpoint_address;          // rx_ep_num  (valid with rx_pkt_valid)
  logic [6:0] device_address;            // rx_addr    (valid with rx_pkt_valid)
  logic [7:0] payload_out;
  logic       payload_out_last;
  logic       payload_out_valid;         // sampled DUT top output; payload stream follows descriptor pulse
  logic [7:0] setup_data;
  logic       setup_valid;
  logic       setup_last;

  // ---------- environment ----------
  logic [1:0] speed;                     // same net as the DUT speed input

  // ---------- probes of DUT-internal nets (NOT top ports; tie them in tb_top) ----------
  logic       rx_pkt_valid;              // = dut.rx_pkt_valid
  logic [3:0] rx_pid;                    // = dut.pid_in  (PID of the released packet, valid with rx_pkt_valid)

  // ---------- optional probes: token being decoded inside RX_TOP ----------
  // Only needed when ep_model.use_query_probe = 1.  Tie to the RX token ep / pid shadow registers.
  logic [3:0] q_ep;
  logic [3:0] q_pid;

  // Optional testbench-side token context. Host BFM calls ep_model.set_target()
  // before driving a token; q_ep/q_pid are only for a verified early RTL probe.
    
    clocking mon_cb @(posedge clk);
        default input #1step;
        input  transaction_type;         
          input      endpoint_stalled;
          input      payload_in;
          input      payload_in_valid;
          input      payload_in_last;
          input      endpoint_space_available;
          input      endpoint_data_available;
         input       transaction_per_frame;
         input       endpoint_nyet;
         input       send_zlp;
         input       ep_q_ok;
                                         
        input        payload_request;
        input        payload_ready;
       input         endpoint_address;         
       input         device_address;           
       input         payload_out;
       input         payload_out_last;
       input         payload_out_valid;        
       input         setup_data;
       input         setup_valid;
       input         setup_last;
                                         
       input         speed;                    
                                         
       input         rx_pkt_valid;             
       input         rx_pid;                   
                                         
       input         q_ep;
       input         q_pid;
                                         
    endclocking

    modport mon_mp (clocking mon_cb, input clk, input rst_n);



endinterface

