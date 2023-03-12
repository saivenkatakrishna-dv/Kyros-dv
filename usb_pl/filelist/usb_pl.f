# Generated filelist -- run from the project root

# Include directories
+incdir+../rtl
+incdir+../agents/phy_agent
+incdir+../agents/ep_agent
+incdir+../env
+incdir+../sequences
+incdir+../tests

#rtl package 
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

# Interfaces (must precede the packages that use them)
../interfaces/phy_if.sv
../interfaces/ep_if.sv

# Agent packages
../agents/phy_agent/phy_agent_pkg.sv
../agents/ep_agent/ep_agent_pkg.sv

# Environment and test packages
../env/usb_pl_env_pkg.sv
../tests/usb_pl_test_pkg.sv

# Top
../top/usb_pl_top.sv
