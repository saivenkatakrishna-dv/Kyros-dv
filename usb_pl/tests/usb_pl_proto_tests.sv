// ============================================================================
// usb_pl_proto_tests.sv -- protocol-layer tests that are not tied to one transfer type
// (packet formats and PIDs, SOF, addressing, endpoint numbers, all transfer types on one bus, response time,
//  constrained-random traffic).
// Endpoint map: EP0 control, EP1 bulk (interrupt at LS), EP2 isochronous (not at LS), EP3 interrupt -- IN and OUT each.
// ============================================================================

class usb_proto_seq_test extends usb_pl_seq_test;
  `uvm_component_utils(usb_proto_seq_test)
  function new(string name = "usb_proto_seq_test", uvm_component parent = null);
    super.new(name, parent);
    dev_addr = 7'd1; delivery_ep = 1;
    hs_intr_mps = 512;
    allow_nyet  = 1;
  endfunction
  virtual function void configure_ep_model();
    int unsigned bm, im;
    bit dirs[2] = '{1'b1, 1'b0};
    case (speed())
      2'b00:   begin bm = 8;  im = 8;    end
      2'b01:   begin bm = 64; im = 64;   end
      default: begin bm = 512; im = 1024; end
    endcase
    foreach (dirs[d]) begin
      ep_m.configure_ep(1, dirs[d], (speed() == 2'b00) ? EP_INT : EP_BULK, bm, 4096);
      if (speed() != 2'b00) ep_m.configure_ep(2, dirs[d], EP_ISO, (speed() == 2'b10) ? 1024 : 1023, 4096);
      ep_m.configure_ep(3, dirs[d], EP_INT, im, 4096);
    end
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(proto_sof_frames_test, proto_sof_frames_sequence, usb_proto_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(proto_sof_error_test, proto_sof_error_sequence, usb_proto_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(proto_sof_mid_transaction_test, proto_sof_mid_transaction_sequence, usb_proto_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(proto_address_sweep_test, proto_address_sweep_sequence, usb_proto_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(proto_endpoint_sweep_test, proto_endpoint_sweep_sequence, usb_proto_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(proto_pid_sweep_test, proto_pid_sweep_sequence, usb_proto_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(proto_stray_handshake_test, proto_stray_handshake_sequence, usb_proto_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(proto_data_no_token_test, proto_data_no_token_sequence, usb_proto_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(proto_packet_shape_test, proto_packet_shape_sequence, usb_proto_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// control, bulk, isochronous and interrupt on one bus, framed by SOFs
`USB_SEQ_TEST_BEGIN(proto_mixed_types_test, proto_mixed_types_sequence, usb_proto_seq_test)
endclass

// response time of NAK / DATA / ACK / STALL / NYET / PING answers with three host gaps
`USB_SEQ_TEST_BEGIN(proto_response_turnaround_test, proto_response_turnaround_sequence, usb_proto_seq_test)
endclass

// constrained random: +PL_TXN=<n> transactions, run with several seeds
`USB_SEQ_TEST_BEGIN(proto_random_mix_test, proto_random_mix_sequence, usb_proto_seq_test)
  virtual function void configure_ep_model();
    super.configure_ep_model();
    ep_m.auto_drain = 1;                      // the application empties the OUT buffers, so they never fill up
  endfunction
endclass

// ---- interrupt addition: wrong data toggle (the same rule as bulk, 8.6.3) ------------------------------------------------
`USB_SEQ_TEST_BEGIN(intr_out_wrong_toggle_test, xfer_out_wrong_toggle_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`undef USB_SEQ_TEST_BEGIN
