class ep_sqr extends uvm_sequencer #(ep_tx);

    `uvm_component_utils(ep_sqr)

    function new(string name = "ep_sqr", uvm_component parent);
        super.new(name, parent);
    endfunction

endclass
