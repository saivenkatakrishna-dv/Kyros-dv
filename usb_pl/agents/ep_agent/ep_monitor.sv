
class ep_monitor extends uvm_monitor;

  `uvm_component_utils(ep_monitor)

  virtual ep_if vif;

  uvm_analysis_port #(ep_tx) ap;

  // Event types
  localparam bit [3:0] EP_EVT_IN_REQ    = 4'b0001;
  localparam bit [3:0] EP_EVT_OUT_DATA  = 4'b0010;
  localparam bit [3:0] EP_EVT_SETUP     = 4'b0100;
  localparam bit [3:0] EP_EVT_TOKEN     = 4'b1000;

  function new(string name = "ep_monitor",
               uvm_component parent);
    super.new(name, parent);
    ap = new("ap", this);
  endfunction


  // Get virtual interface
  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    if (!uvm_config_db#(virtual ep_if)::get(this, "", "vif", vif))
      `uvm_fatal(get_type_name(),
                 "Virtual interface 'vif' not found")
  endfunction


  // Monitor endpoint interface
  virtual task run_phase(uvm_phase phase);

    ep_tx tx;

    forever begin

      @(vif.mon_cb);

      // Do not sample during reset
      if (vif.rst_n !== 1'b1)
        continue;

      // Publish only when a meaningful event occurs
      if (vif.mon_cb.rx_pkt_valid ||
          vif.mon_cb.payload_request ||
          vif.mon_cb.payload_out_valid ||
          vif.mon_cb.setup_valid ||
          vif.mon_cb.in_transaction_ack_valid) begin

        tx = ep_tx::type_id::create("tx");

        // Model -> DUT signals
        tx.transaction_type          = vif.mon_cb.transaction_type;
        tx.endpoint_stalled          = vif.mon_cb.endpoint_stalled;
        tx.payload_in                = vif.mon_cb.payload_in;
        tx.payload_in_valid          = vif.mon_cb.payload_in_valid;
        tx.payload_in_last           = vif.mon_cb.payload_in_last;
        tx.endpoint_space_available  = vif.mon_cb.endpoint_space_available;
        tx.endpoint_data_available   = vif.mon_cb.endpoint_data_available;
        tx.transaction_per_frame     = vif.mon_cb.transaction_per_frame;
        tx.endpoint_nyet             = vif.mon_cb.endpoint_nyet;
        tx.send_zlp                  = vif.mon_cb.send_zlp;
        tx.endpoint_underrun         = vif.mon_cb.endpoint_underrun;
        tx.device_address            = vif.mon_cb.device_address;
        tx.device_addr_valid         = vif.mon_cb.device_addr_valid;
        tx.endpoint_toggle_clr       = vif.mon_cb.endpoint_toggle_clr;
        tx.endpoint_enable           = vif.mon_cb.endpoint_enable;

        // DUT -> Model signals
        tx.payload_request           = vif.mon_cb.payload_request;
        tx.payload_ready             = vif.mon_cb.payload_ready;
        tx.endpoint_address          = vif.mon_cb.endpoint_address;
        tx.in_transaction_ack_valid  = vif.mon_cb.in_transaction_ack_valid;
        tx.payload_out               = vif.mon_cb.payload_out;
        tx.payload_out_last          = vif.mon_cb.payload_out_last;
        tx.payload_out_valid         = vif.mon_cb.payload_out_valid;
        tx.setup_data                = vif.mon_cb.setup_data;
        tx.setup_valid               = vif.mon_cb.setup_valid;
        tx.setup_last                = vif.mon_cb.setup_last;

        // Other signals
        tx.speed                     = vif.mon_cb.speed;
        tx.rx_pkt_valid              = vif.mon_cb.rx_pkt_valid;
        tx.rx_pid                    = vif.mon_cb.rx_pid;

        // Identify event(s) in this cycle
        tx.event_type = 4'b0000;

        if (vif.mon_cb.payload_request)
          tx.event_type |= EP_EVT_IN_REQ;

        if (vif.mon_cb.payload_out_valid)
          tx.event_type |= EP_EVT_OUT_DATA;

        if (vif.mon_cb.setup_valid)
          tx.event_type |= EP_EVT_SETUP;

        if (vif.mon_cb.rx_pkt_valid)
          tx.event_type |= EP_EVT_TOKEN;

        // Publish observation
        //ap.write(tx);

      end

    end

  endtask

endclass

