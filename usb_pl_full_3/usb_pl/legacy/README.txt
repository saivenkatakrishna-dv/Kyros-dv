Old files that no package includes. They were never part of the compile.
  phy_sequence.sv, phy_control_sequence*.sv  generator placeholder / first control library (replaced by usb_*_sequence_lib.sv)
  usb_pl_placeholder_test: tests/usb_pl_test.sv ran phy_sequence; usb_pl_test is now defined in tests/usb_pl_seq_tests.sv (one control read).
