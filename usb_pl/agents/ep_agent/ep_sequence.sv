class ep_sequence extends uvm_sequence #(ep_tx);

    `uvm_object_utils(ep_sequence)

    function new(string name = "ep_sequence");
        super.new(name);
    endfunction

    virtual task body();
        ep_tx req;

            req = ep_tx::type_id::create("req");
            start_item(req);
            if (!req.randomize())
                `uvm_error(get_type_name(), "Transaction randomization failed")
            finish_item(req);
    endtask

endclass
