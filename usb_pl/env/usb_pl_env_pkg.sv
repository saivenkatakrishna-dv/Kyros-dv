package usb_pl_env_pkg;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    import phy_agent_pkg::*;
    import ep_agent_pkg::*;

    `include "usb_pl_env_config.sv"
    `include "usb_pl_sb_core.sv"
    `include "usb_pl_cov.sv"
    `include "usb_pl_scoreboard.sv"
    `include "usb_pl_env.sv"

endpackage
