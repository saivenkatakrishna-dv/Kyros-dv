// ============================================================================
// usb_pl_iso_tests.sv -- isochronous endpoint tests (FS and HS; low speed has no isochronous).
// EP2 IN and OUT isochronous, MPS 1023 (FS) / 1024 (HS).  No handshake, no toggle, no retry (USB 2.0 5.6, 8.5.5).
// ============================================================================

class usb_iso_seq_test extends usb_pl_seq_test;
  `uvm_component_utils(usb_iso_seq_test)
  function new(string name = "usb_iso_seq_test", uvm_component parent = null);
    super.new(name, parent);
    dev_addr = 7'd1; delivery_ep = 2;
  endfunction
  function void cfg_iso(int unsigned ep, bit is_in);
    ep_m.configure_ep(ep, is_in, EP_ISO, (speed() == 2'b10) ? 1024 : 1023, 4096);
  endfunction
  virtual function void configure_ep_model();
    cfg_iso(2, 1'b1);
    cfg_iso(2, 1'b0);
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_in_test, iso_in_sequence, usb_iso_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(iso_out_test, iso_out_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_in_size_sweep_test, iso_in_size_sweep_sequence, usb_iso_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(iso_out_size_sweep_test, iso_out_size_sweep_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_in_no_data_test, iso_in_no_data_sequence, usb_iso_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(iso_in_no_retry_test, iso_in_no_retry_sequence, usb_iso_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(iso_out_error_test, iso_out_error_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_out_oversize_test, iso_out_oversize_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// HS high bandwidth: 2 and 3 transactions per microframe (5.9.2)
`USB_SEQ_TEST_BEGIN(iso_hs_high_bandwidth_in_test, iso_hs_high_bandwidth_in_sequence, usb_iso_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) begin
      ep_m.configure_hs_periodic(2, 1'b1, EP_ISO, 1024, 2);
      ep_m.trans_per_frame = 2'd1;           // transaction_per_frame: 1 = two transactions
    end
    else super.configure_ep_model();
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_hs_high_bandwidth3_in_test, iso_hs_high_bandwidth_in_sequence, usb_iso_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) begin
      ep_m.configure_hs_periodic(2, 1'b1, EP_ISO, 1024, 3);
      ep_m.trans_per_frame = 2'd2;           // 2 = three transactions
    end
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    iso_hs_high_bandwidth_in_sequence h;
    if ($cast(h, s)) h.hb_trans = 3;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_hs_high_bandwidth_out_test, iso_hs_high_bandwidth_out_sequence, usb_iso_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) ep_m.configure_hs_periodic(2, 1'b0, EP_ISO, 1024, 2);
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_hs_high_bandwidth3_out_test, iso_hs_high_bandwidth_out_sequence, usb_iso_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) ep_m.configure_hs_periodic(2, 1'b0, EP_ISO, 1024, 3);
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    iso_hs_high_bandwidth_out_sequence h;
    check_delivery = 1;
    if ($cast(h, s)) h.hb_trans = 3;
  endfunction
endclass

// EP2 IN, EP3 IN, EP4 OUT, EP5 OUT
`USB_SEQ_TEST_BEGIN(iso_multi_endpoint_test, iso_multi_endpoint_sequence, usb_iso_seq_test)
  virtual function void configure_ep_model();
    cfg_iso(2, 1'b1);
    cfg_iso(3, 1'b1);
    cfg_iso(4, 1'b0);
    cfg_iso(5, 1'b0);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 0;                       // two OUT endpoints: the scoreboard checks the delivery of both
  endfunction
endclass

// SOF-framed traffic, frame number wrapping 2047 -> 0; +FRAME_CLKS=<n> shortens the frame
`USB_SEQ_TEST_BEGIN(iso_sof_frame_test, iso_sof_frame_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_wrong_address_endpoint_test, iso_wrong_address_endpoint_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_token_crc5_error_test, iso_token_crc5_error_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_halt_ignored_test, iso_halt_ignored_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(iso_reset_mid_transfer_test, iso_reset_mid_transfer_sequence, usb_iso_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass
