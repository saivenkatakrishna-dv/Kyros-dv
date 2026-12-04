/*
USB PROTOCOL LAYER UVM TEST FILES
=================================

Files included:
  usb_pl_base_test.sv
  usb_setup_test.sv
  usb_out_test.sv
  usb_in_test.sv
  usb_ping_test.sv
  usb_sof_test.sv
  usb_host_ack_test.sv
  usb_transaction_test.sv

INTEGRATION NOTES
-----------------
1. Your phy_agent sequencer handle is named "sqr". All sequences therefore
   start using env.phy_agent.sqr.
2. These tests assume the environment instance is named "env" and its PHY
   agent instance is named "phy_agent".
3. PHY agent is configured UVM_ACTIVE. Endpoint agent is configured
   UVM_PASSIVE. If the reactive endpoint model drives DUT endpoint inputs,
   it must still be instantiated and run independently of the passive monitor.
4. Sequence names and fields follow the earlier sequence definitions in this
   conversation. Verify exact names against your source before compiling.
5. These are templates and have not been compiled or simulated here.
*/
//------------------------------------------------------------
//FILE: usb_pl_base_test.sv
//------------------------------------------------------------

class usb_pl_base_test extends uvm_test;

  `uvm_component_utils(usb_pl_base_test)

  usb_pl_env        env;
  usb_pl_env_config env_cfg;

  function new(string name = "usb_pl_base_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);

    env_cfg = usb_pl_env_config::type_id::create("env_cfg");

    // PHY agent configuration
    env_cfg.phy_cfg =
        phy_agent_config::type_id::create("phy_cfg");
    env_cfg.phy_cfg.is_active = UVM_ACTIVE;

    if (!uvm_config_db#(virtual phy_if)::get(
          this, "", "vif", env_cfg.phy_cfg.vif))
      `uvm_fatal(get_type_name(),
                 "Virtual interface 'phy_vif' not found")

    // Endpoint agent configuration
    env_cfg.ep_cfg =
        ep_agent_config::type_id::create("ep_cfg");
    env_cfg.ep_cfg.is_active = UVM_PASSIVE;

    if (!uvm_config_db#(virtual ep_if)::get(
          this, "", "vif", env_cfg.ep_cfg.vif))
      `uvm_fatal(get_type_name(),
                 "Virtual interface 'ep_vif' not found")

    uvm_config_db#(usb_pl_env_config)::set(
        this, "env", "cfg", env_cfg);

    env = usb_pl_env::type_id::create("env", this);
  endfunction

  virtual function void end_of_elaboration_phase(
      uvm_phase phase);
    super.end_of_elaboration_phase(phase);
    uvm_root::get().print_topology();
  endfunction

endclass


//------------------------------------------------------------
//FILE: usb_setup_test.sv
//------------------------------------------------------------

class usb_setup_test extends usb_pl_base_test;

  `uvm_component_utils(usb_setup_test)

  function new(string name = "usb_setup_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_setup_sequence setup_seq;

    phase.raise_objection(this);
    setup_seq = usb_setup_sequence::type_id::create("setup_seq");
    setup_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_out_test.sv
//------------------------------------------------------------

class usb_out_test extends usb_pl_base_test;

  `uvm_component_utils(usb_out_test)

  function new(string name = "usb_out_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_out_sequence out_seq;

    phase.raise_objection(this);
    out_seq = usb_out_sequence::type_id::create("out_seq");

    out_seq.dev_addr = 7'd1;
    out_seq.ep_num   = 4'd1;
    out_seq.data_pid = 8'hC3; // DATA0
    out_seq.payload  = '{8'h11, 8'h22, 8'h33, 8'h44};

    out_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_in_test.sv
//------------------------------------------------------------

class usb_in_test extends usb_pl_base_test;

  `uvm_component_utils(usb_in_test)

  function new(string name = "usb_in_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_in_sequence in_seq;

    phase.raise_objection(this);
    phase.phase_done.set_drain_time(this,100);
    in_seq = usb_in_sequence::type_id::create("in_seq");
    in_seq.dev_addr = 7'd1;
    in_seq.ep_num   = 4'd1;

    in_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_ping_test.sv
//------------------------------------------------------------

class usb_ping_test extends usb_pl_base_test;

  `uvm_component_utils(usb_ping_test)

  function new(string name = "usb_ping_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_ping_sequence ping_seq;

    phase.raise_objection(this);
    ping_seq = usb_ping_sequence::type_id::create("ping_seq");
    ping_seq.dev_addr = 7'd1;
    ping_seq.ep_num   = 4'd1;

    ping_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_sof_test.sv
//------------------------------------------------------------

class usb_sof_test extends usb_pl_base_test;

  `uvm_component_utils(usb_sof_test)

  function new(string name = "usb_sof_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_sof_sequence sof_seq;

    phase.raise_objection(this);
    sof_seq = usb_sof_sequence::type_id::create("sof_seq");
    sof_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_host_ack_test.sv
//------------------------------------------------------------

class usb_host_ack_test extends usb_pl_base_test;

  `uvm_component_utils(usb_host_ack_test)

  function new(string name = "usb_host_ack_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    usb_host_ack_sequence ack_seq;

    phase.raise_objection(this);
    ack_seq = usb_host_ack_sequence::type_id::create("ack_seq");
    ack_seq.start(env.phy.sqr);
    phase.drop_objection(this);
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_transaction_test.sv
//------------------------------------------------------------

class usb_transaction_test extends usb_pl_base_test;

  `uvm_component_utils(usb_transaction_test)

  function new(string name = "usb_transaction_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);

  usb_transaction_sequence trans_seq;

  phase.raise_objection(this);

  trans_seq =
      usb_transaction_sequence::type_id::create("trans_seq");

  trans_seq.operation   = usb_transaction_sequence::USB_OP_OUT;
  trans_seq.dev_addr    = 7'd1;
  trans_seq.ep_num      = 4'd1;
  trans_seq.out_data_pid = 8'hC3;

  trans_seq.out_payload = new[4];

  trans_seq.out_payload[0] = 8'h11;
  trans_seq.out_payload[1] = 8'h22;
  trans_seq.out_payload[2] = 8'h33;
  trans_seq.out_payload[3] = 8'h44;

  trans_seq.start(env.phy.sqr);

  phase.drop_objection(this);

endtask

endclass

/*
------------------------------------------------------------
RUNNING A TEST
------------------------------------------------------------

Example:
  +UVM_TESTNAME=usb_out_test

Available test names:
  usb_setup_test
  usb_out_test
  usb_in_test
  usb_ping_test
  usb_sof_test
  usb_host_ack_test
  usb_transaction_test

END OF FILE
*/



//------------------------------------------------------------
// CONTROL TRANSFER TESTS
// Requires usb_control_sequences.sv to be compiled before this file.
// Sequencer path follows the existing tests: env.phy.sqr.
//------------------------------------------------------------


class ctrl_no_data_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_no_data_test)

  function new(string name = "ctrl_no_data_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_no_data_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_no_data_sequence::type_id::create("seq");
    seq.dev_addr = 7'd0;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_basic_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_basic_test)

  function new(string name = "ctrl_in_basic_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_basic_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_basic_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;
    env.ep.ep_m.set_func_addr(7'd1);

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_basic_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_basic_test)

  function new(string name = "ctrl_out_basic_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_basic_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_basic_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_multi_pkt_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_multi_pkt_test)

  function new(string name = "ctrl_in_multi_pkt_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_multi_pkt_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_multi_pkt_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_multi_pkt_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_multi_pkt_test)

  function new(string name = "ctrl_out_multi_pkt_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_multi_pkt_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_multi_pkt_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_short_pkt_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_short_pkt_test)

  function new(string name = "ctrl_in_short_pkt_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_short_pkt_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_short_pkt_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_zlp_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_zlp_test)

  function new(string name = "ctrl_in_zlp_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_zlp_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_zlp_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_exact_mps_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_exact_mps_test)

  function new(string name = "ctrl_in_exact_mps_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_exact_mps_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_exact_mps_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_multi_mps_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_multi_mps_test)

  function new(string name = "ctrl_in_multi_mps_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_multi_mps_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_multi_mps_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_exact_mps_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_exact_mps_test)

  function new(string name = "ctrl_out_exact_mps_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_exact_mps_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_exact_mps_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_multi_mps_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_multi_mps_test)

  function new(string name = "ctrl_out_multi_mps_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_multi_mps_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_multi_mps_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_zero_length_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_zero_length_test)

  function new(string name = "ctrl_out_zero_length_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_zero_length_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_zero_length_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_toggle_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_toggle_test)

  function new(string name = "ctrl_in_toggle_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_toggle_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_toggle_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_toggle_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_toggle_test)

  function new(string name = "ctrl_out_toggle_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_toggle_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_toggle_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_nak_retry_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_nak_retry_test)

  function new(string name = "ctrl_in_nak_retry_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_nak_retry_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_nak_retry_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_out_nak_retry_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_out_nak_retry_test)

  function new(string name = "ctrl_out_nak_retry_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_out_nak_retry_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_out_nak_retry_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_in_no_ack_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_in_no_ack_test)

  function new(string name = "ctrl_in_no_ack_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_in_no_ack_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_in_no_ack_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_duplicate_out_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_duplicate_out_test)

  function new(string name = "ctrl_duplicate_out_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_duplicate_out_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_duplicate_out_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_setup_crc_error_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_setup_crc_error_test)

  function new(string name = "ctrl_setup_crc_error_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_setup_crc_error_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_setup_crc_error_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_data_crc_error_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_data_crc_error_test)

  function new(string name = "ctrl_data_crc_error_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_data_crc_error_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_data_crc_error_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_invalid_setup_length_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_invalid_setup_length_test)

  function new(string name = "ctrl_invalid_setup_length_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_invalid_setup_length_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_invalid_setup_length_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_stall_data_stage_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_stall_data_stage_test)

  function new(string name = "ctrl_stall_data_stage_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_stall_data_stage_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_stall_data_stage_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_stall_status_stage_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_stall_status_stage_test)

  function new(string name = "ctrl_stall_status_stage_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_stall_status_stage_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_stall_status_stage_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_new_setup_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_new_setup_test)

  function new(string name = "ctrl_new_setup_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_new_setup_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_new_setup_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



class ctrl_back_to_back_test extends usb_pl_base_test;

  `uvm_component_utils(ctrl_back_to_back_test)

  function new(string name = "ctrl_back_to_back_test",
               uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual task run_phase(uvm_phase phase);
    ctrl_back_to_back_sequence seq;

    phase.raise_objection(this);
    seq = ctrl_back_to_back_sequence::type_id::create("seq");
    seq.dev_addr = 7'd1;
    seq.ep_num   = 4'd0;

    // EP0 MPS and Endpoint Model data/readiness must match the scenario.
    seq.start(env.phy.sqr);

    phase.drop_objection(this);
  endtask

endclass



/*
------------------------------------------------------------
UPDATED CONTROL TEST RUN NAMES
------------------------------------------------------------

Priority 1:
  +UVM_TESTNAME=ctrl_no_data_test
  +UVM_TESTNAME=ctrl_in_basic_test
  +UVM_TESTNAME=ctrl_out_basic_test
  +UVM_TESTNAME=ctrl_in_multi_pkt_test
  +UVM_TESTNAME=ctrl_out_multi_pkt_test

Priority 2:
  +UVM_TESTNAME=ctrl_in_short_pkt_test
  +UVM_TESTNAME=ctrl_in_zlp_test
  +UVM_TESTNAME=ctrl_in_exact_mps_test
  +UVM_TESTNAME=ctrl_in_multi_mps_test
  +UVM_TESTNAME=ctrl_out_exact_mps_test
  +UVM_TESTNAME=ctrl_out_multi_mps_test
  +UVM_TESTNAME=ctrl_out_zero_length_test

Priority 3:
  +UVM_TESTNAME=ctrl_in_toggle_test
  +UVM_TESTNAME=ctrl_out_toggle_test
  +UVM_TESTNAME=ctrl_in_nak_retry_test
  +UVM_TESTNAME=ctrl_out_nak_retry_test
  +UVM_TESTNAME=ctrl_in_no_ack_test
  +UVM_TESTNAME=ctrl_duplicate_out_test

Priority 4:
  +UVM_TESTNAME=ctrl_setup_crc_error_test
  +UVM_TESTNAME=ctrl_data_crc_error_test
  +UVM_TESTNAME=ctrl_invalid_setup_length_test
  +UVM_TESTNAME=ctrl_stall_data_stage_test
  +UVM_TESTNAME=ctrl_stall_status_stage_test
  +UVM_TESTNAME=ctrl_new_setup_test
  +UVM_TESTNAME=ctrl_back_to_back_test

NOTE:
- The sequence library must be compiled before this test file.
- Existing packet-level tests are retained.
- These wrappers use env.phy.sqr, matching the existing test bodies.
- Endpoint Model configuration is needed for IN payload, NAK and STALL cases.
- Review sequence-specific MPS/data-length setup before claiming a scenario
  has been exercised; wrappers alone do not configure endpoint payloads.
*/

