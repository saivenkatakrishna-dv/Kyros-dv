
class phy_monitor extends uvm_monitor;

  `uvm_component_utils(phy_monitor)

  // Virtual PHY interface
  virtual phy_if vif;

  // Analysis port to publish observed PHY transactions
  uvm_analysis_port #(phy_tx) ap;

  // Constructor
  function new(string name = "phy_monitor",
               uvm_component parent);

    super.new(name, parent);

    ap = new("ap", this);

  endfunction


  //========================================================
  // BUILD PHASE
  //========================================================

  virtual function void build_phase(uvm_phase phase);

    super.build_phase(phase);

    if (!uvm_config_db#(virtual phy_if)::get(
          this, "", "vif", vif)) begin

      `uvm_fatal(get_type_name(),
                 "Virtual interface 'vif' not found")

    end

  endfunction


  //========================================================
  // RUN PHASE
  //========================================================

  virtual task run_phase(uvm_phase phase);

    phy_tx tx;

    `uvm_info(get_type_name(),
              "PHY monitor started",
              UVM_MEDIUM)

    // Wait until reset is deasserted
    wait (vif.rst_n === 1'b1);

    forever begin

      // Sample DUT PHY outputs at every clocking event
      @(vif.mon_cb);

      // Ignore samples during reset
      if (vif.rst_n !== 1'b1)
        continue;

      // Check whether DUT is transmitting a valid byte
      if (vif.mon_cb.tx_byte_valid) begin

        // Create a new PHY transaction
        tx = phy_tx::type_id::create("tx", this);

        // Capture DUT transmitted byte
        tx.rx_byte       = vif.mon_cb.tx_byte;
        tx.rx_byte_valid = vif.mon_cb.tx_byte_valid;

        // Capture packet boundary information
        tx.rx_sop        = vif.mon_cb.tx_byte_sop;
        tx.rx_eop        = vif.mon_cb.tx_byte_eop;

        // DUT TX is active for this observed byte
        tx.rx_active     = 1'b1;

        // No error information is available on the DUT TX interface
        tx.rx_stuff_error = 1'b0;
        tx.rx_sync_error  = 1'b0;
        tx.rx_align_error = 1'b0;
        tx.rx_line_error  = 1'b0;

        // Publish observed transaction
        //ap.write(tx);

        `uvm_info(get_type_name(),
                  $sformatf(
                    "DUT TX: BYTE=0x%02h SOP=%0b EOP=%0b",
                    tx.rx_byte,
                    tx.rx_sop,
                    tx.rx_eop),
                  UVM_HIGH)

      end

    end

  endtask


  //========================================================
  // REPORT PHASE
  //========================================================

  virtual function void report_phase(uvm_phase phase);

    super.report_phase(phase);

    `uvm_info(get_type_name(),
              "PHY monitor execution completed",
              UVM_MEDIUM)

  endfunction

endclass

