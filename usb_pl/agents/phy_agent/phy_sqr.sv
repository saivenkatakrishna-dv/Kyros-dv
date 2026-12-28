class phy_sqr extends uvm_sequencer #(phy_tx);
  `uvm_component_utils(phy_sqr)

  uvm_tlm_analysis_fifo #(phy_rsp) response_fifo;
  virtual phy_if vif;

  function new(string name="phy_sqr",uvm_component parent);
    super.new(name,parent);
    response_fifo=new("response_fifo",this);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual phy_if)::get(this,"","vif",vif))
      `uvm_fatal(get_type_name(),"Virtual interface 'vif' not found")
  endfunction
endclass
