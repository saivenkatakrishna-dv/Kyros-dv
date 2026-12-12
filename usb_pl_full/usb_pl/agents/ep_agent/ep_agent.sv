class ep_agent extends uvm_agent;

    `uvm_component_utils(ep_agent)

    ep_agent_config cfg;

    ep_sqr     sqr;
    ep_driver  drv;
    ep_monitor mon;
    ep_model   ep_m;

    // Re-exported monitor port: connect scoreboards / coverage here
    uvm_analysis_port #(ep_tx) ap;

    function new(string name = "ep_agent", uvm_component parent);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);

        if (!uvm_config_db#(ep_agent_config)::get(this, "", "cfg", cfg))
            `uvm_fatal(get_type_name(), "Agent configuration 'cfg' not found")

        is_active = cfg.is_active;

        // Children (driver, monitor) pick up the virtual interface from here
        uvm_config_db#(virtual ep_if)::set(this, "*", "vif", cfg.vif);

        mon = ep_monitor::type_id::create("mon", this);
        ep_m = ep_model::type_id::create("ep_m", this);

        if (get_is_active() == UVM_ACTIVE) begin
            sqr = ep_sqr::type_id::create("sqr", this);
           // drv = ep_driver::type_id::create("drv", this);
        end
    endfunction

    virtual function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);

        ap = mon.ap;

        if (get_is_active() == UVM_ACTIVE)
            drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction

endclass
