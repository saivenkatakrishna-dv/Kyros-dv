class ep_model extends uvm_component;


`uvm_component_utils(ep_model)

virtual ep_if vif;

ep_tx tx;

function new(string name="ep_model",uvm_component parent);
  super.new(name,parent);
endfunction

function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    tx = ep_tx::type_id::create("tx");
    if(!uvm_config_db#(virtual ep_if)::get(this,"","vif",vif))
    `uvm_fatal("ep","ep_vif not set")
endfunction



task run();
    
endtask

task run_phase(uvm_phase phase);
    super.run_phase(phase);
    run();
endtask

endclass 
