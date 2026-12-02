class phy_agent extends uvm_agent;

    `uvm_component_utils(phy_agent)

    phy_agent_config cfg;

    phy_sqr     sqr;
    phy_driver  drv;
    phy_monitor mon;

    // Re-exported monitor port: connect scoreboards / coverage here
    uvm_analysis_port #(phy_tx) ap;

    function new(string name = "phy_agent", uvm_component parent);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);

        if (!uvm_config_db#(phy_agent_config)::get(this, "", "cfg", cfg))
            `uvm_fatal(get_type_name(), "Agent configuration 'cfg' not found")

        is_active = cfg.is_active;

        // Children (driver, monitor) pick up the virtual interface from here
        uvm_config_db#(virtual phy_if)::set(this, "*", "vif", cfg.vif);

        mon = phy_monitor::type_id::create("mon", this);

        if (get_is_active() == UVM_ACTIVE) begin
            sqr = phy_sqr::type_id::create("sqr", this);
            drv = phy_driver::type_id::create("drv", this);
        end
    endfunction

    virtual function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);

        ap = mon.ap;

        if (get_is_active() == UVM_ACTIVE)
            drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction

endclass
