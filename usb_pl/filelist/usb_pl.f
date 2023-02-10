// usb_pl file list -- run from the sim/ directory:   xrun -access +rwc -sv -uvm -f ../filelist/usb_pl.f -timescale 1ns/1ps +UVM_TESTNAME=<test>
// (scripts/run_regression.py passes this file to every run)

// Include directories (every `include in the packages below is found through these)
+incdir+../rtl
+incdir+../interfaces
+incdir+../agents/phy_agent
+incdir+../agents/ep_agent
+incdir+../env
//+incdir+../sequences
+incdir+../tests
+incdir+../top

// ---------------- RTL (protocol layer) ----------------
../rtl/buffer_fifo.sv
../rtl/crc_16_gen.sv
../rtl/data_toggle_synchronizer.sv
../rtl/ctrl_data_toggle_synchronizer.sv
../rtl/iso_data_toggle_synchronizer.sv
../rtl/data_pid_generator.sv
../rtl/iso_trans2_data_pid_generator.sv
../rtl/iso_trans3_data_pid_generator.sv
../rtl/data_pid_generator_top.sv
../rtl/transmiting_controller.sv
../rtl/rx_fsm.sv
../rtl/rx_top.sv
../rtl/bt_timer.sv
../rtl/bt_fsm_controller.sv
../rtl/bt_top.sv
../rtl/tx_top_protocol.sv
../rtl/protocol_layer_top.sv

// ---------------- Interfaces (must precede the packages that use them) ----------------
../interfaces/phy_if.sv
../interfaces/ep_if.sv

// ---------------- PHY agent package ----------------
// ../agents/phy_agent/phy_agent_pkg.sv includes: phy_tx.sv phy_rsp.sv phy_sqr.sv
//   usb_packet_sequence_lib.sv usb_seq_common.sv usb_control_sequence_lib.sv usb_interrupt_sequence_lib.sv
//   phy_driver.sv phy_monitor.sv phy_agent_config.sv phy_agent.sv
../agents/phy_agent/phy_agent_pkg.sv

// ---------------- EP agent package ----------------
// ../agents/ep_agent/ep_agent_pkg.sv includes: ep_tx.sv ep_sequence.sv ep_sqr.sv ep_driver.sv ep_monitor.sv
//   ep_types.sv ep_model.sv ep_agent_config.sv ep_agent.sv
../agents/ep_agent/ep_agent_pkg.sv

// ---------------- Environment package ----------------
// ../env/usb_pl_env_pkg.sv includes: usb_pl_env_config.sv usb_pl_sb_core.sv usb_pl_scoreboard.sv usb_pl_env.sv
../env/usb_pl_env_pkg.sv

// ---------------- Test package ----------------
// ../tests/usb_pl_test_pkg.sv includes: usb_pl_base_test.sv usb_pl_seq_tests.sv (usb_pl_test is defined there)
../tests/usb_pl_test_pkg.sv

// ---------------- Top ----------------
../top/usb_pl_top.sv
