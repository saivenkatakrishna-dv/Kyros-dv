class phy_monitor extends uvm_monitor;
  `uvm_component_utils(phy_monitor)

  virtual phy_if vif;
  uvm_analysis_port #(phy_tx) ap;
  uvm_analysis_port #(phy_rsp) rsp_ap;

  function new(string name="phy_monitor",uvm_component parent);
    super.new(name,parent);
    ap=new("ap",this);
    rsp_ap=new("rsp_ap",this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual phy_if)::get(this,"","vif",vif))
      `uvm_fatal(get_type_name(),"Virtual interface 'vif' not found")
  endfunction

  task run_phase(uvm_phase phase);
    phy_tx tx;
    phy_rsp rsp;
    bit collecting;

    collecting=0;
    rsp=null;
    `uvm_info(get_type_name(),"PHY monitor started",UVM_MEDIUM)
    wait(vif.rst_n===1'b1);

    forever begin
      @(vif.mon_cb);
      if (vif.rst_n!==1'b1) begin
        collecting=0;
        rsp=null;
        continue;
      end

      // Preserve existing byte-level DUT-TX observation port.
      // TX bytes are consumed only on valid && ready. This is important now
      // that protocol_layer_top exposes tx_byte_ready as a PHY input.
      if (vif.mon_cb.tx_byte_valid && vif.mon_cb.tx_byte_ready) begin
        tx=phy_tx::type_id::create("tx",this);
        tx.rx_byte=vif.mon_cb.tx_byte;
        tx.rx_byte_valid=1'b1;
        tx.rx_sop=vif.mon_cb.tx_byte_sop;
        tx.rx_eop=vif.mon_cb.tx_byte_eop;
        tx.rx_active=1'b1;
        tx.rx_stuff_error=0;
        tx.rx_sync_error=0;
        tx.rx_align_error=0;
        tx.rx_line_error=0;
        tx.force_bitstuff_err=vif.mon_cb.force_bitstuff_err;
        ap.write(tx);

        // Packet collector assumes SOP/EOP accompany valid byte.
        if (vif.mon_cb.tx_byte_sop) begin
          rsp=phy_rsp::type_id::create("rsp");
          rsp.bytes.delete();
          collecting=1;
        end

        if (collecting)
          rsp.bytes.push_back(vif.mon_cb.tx_byte);
        else
          `uvm_warning("PHY_MON","DUT TX byte without SOP; response packet not collected")

        if (collecting && vif.mon_cb.tx_byte_eop) begin
          rsp.end_ns = $realtime / 1ns;
          `uvm_info("PHY_MON",rsp.convert2string(),UVM_MEDIUM)
          rsp_ap.write(rsp);
          rsp=null;
          collecting=0;
        end
      end
    end
  endtask

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info(get_type_name(),"PHY monitor execution completed",UVM_MEDIUM)
  endfunction
endclass
