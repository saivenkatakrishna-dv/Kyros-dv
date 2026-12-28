package usb_pl_test_pkg;

    import uvm_pkg::*;
    `include "uvm_macros.svh"

    import phy_agent_pkg::*;
    import ep_agent_pkg::*;
    import usb_pl_env_pkg::*;

    `include "usb_pl_base_test.sv"
    `include "usb_pl_seq_tests.sv"
    `include "usb_pl_bulk_tests.sv"
    `include "usb_pl_iso_tests.sv"
    `include "usb_pl_proto_tests.sv"

endpackage
