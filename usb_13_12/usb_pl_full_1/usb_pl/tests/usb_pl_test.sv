class usb_pl_test extends usb_pl_base_test;

    `uvm_component_utils(usb_pl_test)

    function new(string name = "usb_pl_test", uvm_component parent);
        super.new(name, parent);
    endfunction

    virtual task run_phase(uvm_phase phase);
        phy_sequence phy_seq;

        phase.raise_objection(this);
        fork

            begin
                phy_seq = phy_sequence::type_id::create("phy_seq");
                phy_seq.start(env.phy.sqr);
            end
        join
        phase.drop_objection(this);
    endtask

endclass
