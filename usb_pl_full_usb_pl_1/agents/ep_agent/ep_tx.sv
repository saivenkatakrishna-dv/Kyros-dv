
class ep_tx extends uvm_sequence_item;


   // Endpoint model -> DUT signals
  bit [1:0] transaction_type;
  bit       endpoint_stalled;

  bit [7:0] payload_in;
  bit       payload_in_valid;
  bit       payload_in_last;

  bit       endpoint_space_available;
  bit       endpoint_data_available;

  bit [1:0] transaction_per_frame;
  bit       endpoint_nyet;
  bit       send_zlp;
  bit       endpoint_underrun;
  bit [6:0] device_address;
  bit       device_addr_valid;
  bit [15:0] endpoint_toggle_clr;
  bit [15:0] endpoint_enable;


  // DUT -> Endpoint model signals
  bit       payload_request;
  bit       payload_ready;

  bit [3:0] endpoint_address;
  bit       in_transaction_ack_valid;

  bit [7:0] payload_out;
  bit       payload_out_last;
  bit       payload_out_valid;

  bit [7:0] setup_data;
  bit       setup_valid;
  bit       setup_last;


  // Additional information
  bit [1:0] speed;

  bit       rx_pkt_valid;
  bit [3:0] rx_pid;

  int unsigned cycle_count;

  // 0: General observation
  // 1: IN payload request
  // 2: OUT payload
  // 3: SETUP payload
  // 4: Endpoint token notification
  bit [3:0] event_type;
  
  `uvm_object_utils_begin(ep_tx)

    // Endpoint model -> DUT
    `uvm_field_int(transaction_type,       UVM_ALL_ON)
    `uvm_field_int(endpoint_stalled,       UVM_ALL_ON)
    `uvm_field_int(payload_in,             UVM_ALL_ON)
    `uvm_field_int(payload_in_valid,       UVM_ALL_ON)
    `uvm_field_int(payload_in_last,        UVM_ALL_ON)
    `uvm_field_int(endpoint_space_available, UVM_ALL_ON)
    `uvm_field_int(endpoint_data_available, UVM_ALL_ON)
    `uvm_field_int(transaction_per_frame,  UVM_ALL_ON)
    `uvm_field_int(endpoint_nyet,          UVM_ALL_ON)
    `uvm_field_int(endpoint_underrun,      UVM_ALL_ON)
    `uvm_field_int(device_addr_valid,      UVM_ALL_ON)
    `uvm_field_int(endpoint_toggle_clr,    UVM_ALL_ON)
    `uvm_field_int(endpoint_enable,        UVM_ALL_ON)
    `uvm_field_int(send_zlp,               UVM_ALL_ON)

    // DUT -> Endpoint model
    `uvm_field_int(payload_request,        UVM_ALL_ON)
    `uvm_field_int(payload_ready,          UVM_ALL_ON)
    `uvm_field_int(endpoint_address,       UVM_ALL_ON)
    `uvm_field_int(device_address,         UVM_ALL_ON)
    `uvm_field_int(in_transaction_ack_valid, UVM_ALL_ON)
    `uvm_field_int(payload_out,             UVM_ALL_ON)
    `uvm_field_int(payload_out_last,        UVM_ALL_ON)
    `uvm_field_int(payload_out_valid,       UVM_ALL_ON)
    `uvm_field_int(setup_data,              UVM_ALL_ON)
    `uvm_field_int(setup_valid,             UVM_ALL_ON)
    `uvm_field_int(setup_last,              UVM_ALL_ON)

    // Additional information
    `uvm_field_int(speed,                   UVM_ALL_ON)
    `uvm_field_int(rx_pkt_valid,            UVM_ALL_ON)
    `uvm_field_int(rx_pid,                  UVM_ALL_ON)
    `uvm_field_int(cycle_count,             UVM_ALL_ON)
    `uvm_field_int(event_type,              UVM_ALL_ON)

  `uvm_object_utils_end


 


  function new(string name = "ep_tx");
    super.new(name);
  endfunction



endclass

