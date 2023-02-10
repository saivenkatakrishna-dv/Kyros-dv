class usb_pl_env extends uvm_env;

    `uvm_component_utils(usb_pl_env)

    usb_pl_env_config cfg;

    phy_agent phy;
    ep_agent ep;
    usb_pl_scoreboard scoreboard;

    function new(string name = "usb_pl_env", uvm_component parent);
        super.new(name, parent);
    endfunction

    virtual function void build_phase(uvm_phase phase);
        super.build_phase(phase);

        if (!uvm_config_db#(usb_pl_env_config)::get(this, "", "cfg", cfg))
            `uvm_fatal(get_type_name(), "Environment configuration 'cfg' not found")

        uvm_config_db#(phy_agent_config)::set(this, "phy", "cfg", cfg.phy_cfg);
        phy = phy_agent::type_id::create("phy", this);
        uvm_config_db#(ep_agent_config)::set(this, "ep", "cfg", cfg.ep_cfg);
        ep = ep_agent::type_id::create("ep", this);
        // the scoreboard samples both interfaces itself, every clock
        uvm_config_db#(virtual phy_if)::set(this, "scoreboard", "phy_vif", cfg.phy_cfg.vif);
        uvm_config_db#(virtual ep_if)::set(this, "scoreboard", "ep_vif", cfg.ep_cfg.vif);
        scoreboard = usb_pl_scoreboard::type_id::create("scoreboard", this);
    endfunction

    virtual function void connect_phase(uvm_phase phase);
        super.connect_phase(phase);

        phy.ap.connect(scoreboard.phy_imp);
        ep.ap.connect(scoreboard.ep_imp);
    endfunction

endclass
