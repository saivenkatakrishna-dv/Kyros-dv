
class phy_driver extends uvm_driver #(phy_tx);

  `uvm_component_utils(phy_driver)

  // Virtual PHY interface
  virtual phy_if vif;

  // Constructor
  function new(string name = "phy_driver",
               uvm_component parent);
    super.new(name, parent);
  endfunction


    bit  flag;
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
  // DRIVE IDLE VALUES
  //========================================================

  virtual task drive_idle();

    vif.drv_cb.rx_active      <= 1'b0;
    vif.drv_cb.rx_sop         <= 1'b0;
    vif.drv_cb.rx_eop         <= 1'b0;
    vif.drv_cb.rx_byte        <= 8'h00;
    vif.drv_cb.rx_byte_valid  <= 1'b0;

    vif.drv_cb.rx_stuff_error <= 1'b0;
    vif.drv_cb.rx_sync_error  <= 1'b0;
    vif.drv_cb.rx_align_error <= 1'b0;
    vif.drv_cb.rx_line_error  <= 1'b0;

  endtask


  //========================================================
  // RUN PHASE
  //========================================================

  virtual task run_phase(uvm_phase phase);

    `uvm_info(get_type_name(),
              "PHY driver started",
              UVM_MEDIUM)

    // Initialize PHY inputs to idle
    drive_idle();

    // Wait until reset is deasserted
    wait (vif.rst_n === 1'b1);

    forever begin

      // Get the next item from the sequencer
      seq_item_port.get_next_item(req);

      // Drive the PHY transaction
      drive_transaction(req);

      // Inform sequencer that the item is completed
      seq_item_port.item_done();

    end
    repeat(10) @(posedge vif.clk);
  endtask


  //========================================================
  // DRIVE PHY TRANSACTION
  //========================================================

  virtual task drive_transaction(phy_tx t);

    // Do not drive transaction while reset is active
    if (vif.rst_n !== 1'b1) begin

      drive_idle();

      wait (vif.rst_n === 1'b1);

    end

    // Drive signals at the PHY clocking event
    @(vif.drv_cb);

    // Check reset again at the driving boundary
    if (vif.rst_n !== 1'b1) begin

      drive_idle();

      wait (vif.rst_n === 1'b1);

      @(vif.drv_cb);

    end
    // Drive host-to-device PHY signals
    vif.drv_cb.rx_active      <= t.rx_active;
    vif.drv_cb.rx_sop         <= t.rx_sop;
    
   // flag<=t.rx_eop;
    vif.drv_cb.rx_eop         <= t.rx_eop;

    vif.drv_cb.rx_byte        <= t.rx_byte;
    vif.drv_cb.rx_byte_valid  <= t.rx_byte_valid;

    // Drive PHY error indicators
    vif.drv_cb.rx_stuff_error <= t.rx_stuff_error;
    vif.drv_cb.rx_sync_error  <= t.rx_sync_error;
    vif.drv_cb.rx_align_error <= t.rx_align_error;
    vif.drv_cb.rx_line_error  <= t.rx_line_error;

    `uvm_info(get_type_name(),
              $sformatf(
                "PHY Drive: active=%0b SOP=%0b EOP=%0b BYTE=0x%02h VALID=%0b",
                t.rx_active,
                t.rx_sop,
                t.rx_eop,
                t.rx_byte,
                t.rx_byte_valid),
              UVM_HIGH)
    //repeat(10) @(posedge vif.clk );
  endtask


  //========================================================
  // REPORT PHASE
  //========================================================

  virtual function void report_phase(uvm_phase phase);

    super.report_phase(phase);

    `uvm_info(get_type_name(),
              "PHY driver execution completed",
              UVM_MEDIUM)

  endfunction

endclass

