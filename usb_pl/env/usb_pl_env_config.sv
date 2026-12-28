class usb_pl_env_config extends uvm_object;

    `uvm_object_utils(usb_pl_env_config)

    phy_agent_config phy_cfg;
    ep_agent_config ep_cfg;

    function new(string name = "usb_pl_env_config");
        super.new(name);
    endfunction

endclass
