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

// ---- interrupt additions: HS high-bandwidth endpoints (USB 2.0 5.9.1), HS only ---------------------------------------------
// 3 transactions per microframe, full-size packets
`USB_SEQ_TEST_BEGIN(intr_hs_high_bandwidth3_test, intr_hs_high_bandwidth_sequence, usb_intr_hb_test)
  virtual function void hb_params(); hb_n = 3; hb_full = 1; endfunction
endclass

// OUT endpoint, 3 transactions per microframe, full-size packets
`USB_SEQ_TEST_BEGIN(intr_hs_high_bandwidth_out_test, intr_hs_high_bandwidth_out_sequence, usb_intr_hb_test)
  virtual function void hb_params(); hb_n = 3; hb_full = 1; hb_out = 1; endfunction
endclass

// NAK inside a microframe: the host stops until the next period
`USB_SEQ_TEST_BEGIN(intr_hs_high_bandwidth_nak_test, intr_hs_high_bandwidth_nak_sequence, usb_intr_hb_test)
  virtual function void hb_params(); hb_n = 3; endfunction
endclass

// lost host ACK: retry inside the same microframe
`USB_SEQ_TEST_BEGIN(intr_hs_high_bandwidth_retry_test, intr_hs_high_bandwidth_retry_sequence, usb_intr_hb_test)
  virtual function void hb_params(); hb_n = 3; endfunction
endclass

// ============================================================================
// Round 9: control status stage / STALL / SETUP retry / EP0 MPS, interrupt sizes and halt (USB 2.0 8.5.3, 5.5.3, 5.7.3, 8.5.4)
// ============================================================================

// control write: status IN NAKed 3 times (function busy), then the zero-length packet
`USB_SEQ_TEST_BEGIN(ctrl_status_in_nak_test, ctrl_status_in_nak_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.set_nak_tokens(0, 3, 0);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// control read: status OUT NAKed 3 times, then ACK
`USB_SEQ_TEST_BEGIN(ctrl_status_out_nak_test, ctrl_status_out_nak_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.set_nak_tokens(0, 0, 3);
  endfunction
endclass

// control write: the status zero-length packet is sent again while the host does not ACK it
`USB_SEQ_TEST_BEGIN(ctrl_status_zlp_repeat_test, ctrl_status_zlp_repeat_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// control read: ACK of the last data packet lost, the status OUT is its proof
`USB_SEQ_TEST_BEGIN(ctrl_last_in_ack_lost_test, ctrl_last_in_ack_lost_sequence, usb_ctrl_seq_test)
endclass

// STALL on every IN / OUT until the next SETUP
`USB_SEQ_TEST_BEGIN(ctrl_stall_until_setup_test, ctrl_stall_until_setup_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.stall_ep0_after_setup = 1;
  endfunction
endclass

// HS: PING starts the status stage of a control read (HS only)
`USB_SEQ_TEST_BEGIN(ctrl_hs_status_ping_test, ctrl_hs_status_ping_sequence, usb_ctrl_seq_test)
endclass

// the same SETUP twice (control read and control write)
`USB_SEQ_TEST_BEGIN(ctrl_setup_retry_test, ctrl_setup_retry_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// endpoint-zero maximum packet size: 8 (LS, FS), 16 and 32 (FS). At other speeds the default size is kept.
`USB_SEQ_TEST_BEGIN(ctrl_mps8_test, ctrl_mps_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b00 || speed() == 2'b01) begin
      mps_override = 8;
      ep_m.configure_ep(0, 1'b0, EP_CTRL, 8, 1024);
    end
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_mps16_test, ctrl_mps_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b01) begin
      mps_override = 16;
      ep_m.configure_ep(0, 1'b0, EP_CTRL, 16, 1024);
    end
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_mps32_test, ctrl_mps_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b01) begin
      mps_override = 32;
      ep_m.configure_ep(0, 1'b0, EP_CTRL, 32, 1024);
    end
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// interrupt: every packet length up to the maximum packet size
`USB_SEQ_TEST_BEGIN(intr_in_size_sweep_test, intr_in_size_sweep_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_out_size_sweep_test, intr_out_size_sweep_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// interrupt maximum packet size 8 (all speeds), 16 and 32 (FS, HS)
`USB_SEQ_TEST_BEGIN(intr_mps8_test, intr_mps_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    mps_override = 8;
    cfg_int(1, 1'b1, 8);
    cfg_int(1, 1'b0, 8);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_mps16_test, intr_mps_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    if (speed() != 2'b00) begin
      mps_override = 16;
      cfg_int(1, 1'b1, 16);
      cfg_int(1, 1'b0, 16);
    end
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_mps32_test, intr_mps_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    if (speed() != 2'b00) begin
      mps_override = 32;
      cfg_int(1, 1'b1, 32);
      cfg_int(1, 1'b0, 32);
    end
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// interrupt: halted endpoint with data waiting
`USB_SEQ_TEST_BEGIN(intr_halt_with_data_test, intr_halt_with_data_sequence, usb_intr_seq_test)
endclass

// HS interrupt OUT: endpoint_nyet is forced high, the DUT must still answer ACK
`USB_SEQ_TEST_BEGIN(intr_hs_out_no_nyet_test, intr_hs_out_no_nyet_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    super.configure_ep_model();
    ep_m.force_nyet = 1;
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`undef USB_SEQ_TEST_BEGIN
