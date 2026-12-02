class phy_sqr extends uvm_sequencer #(phy_tx);

    `uvm_component_utils(phy_sqr)

    function new(string name = "phy_sqr", uvm_component parent);
        super.new(name, parent);
    endfunction

endclass
