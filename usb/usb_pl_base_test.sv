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
