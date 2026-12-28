class ep_driver extends uvm_driver #(ep_tx);

    `uvm_component_utils(ep_driver)

    virtual ep_if vif;

    function new(string name = "ep_driver", uvm_component parent);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);
        if (!uvm_config_db#(virtual ep_if)::get(this, "", "vif", vif))
            `uvm_fatal(get_type_name(), "Virtual interface 'vif' not found")
    endfunction

    virtual task run_phase(uvm_phase phase);
        forever begin
            seq_item_port.get_next_item(req);
            drive_transaction(req);
            seq_item_port.item_done();
        end
    endtask

   
    // Example valid/ready handshake -- replace with your protocol.
    // TODO: handle reset asserted in the middle of a transfer.
    virtual task drive_transaction(ep_tx t);
    endtask

endclass
