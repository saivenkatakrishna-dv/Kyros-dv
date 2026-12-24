// ============================================================================
// usb_pl_bulk_tests.sv -- bulk endpoint tests (FS and HS; low speed has no bulk).
//
// Most tests run the interrupt sequences on a bulk endpoint: IN / OUT, data toggle, NAK, STALL, retry, token and
// data errors, reset and the timing edges follow the same rules for bulk (USB 2.0 5.8, 8.5.2, 8.6).
// Bulk-only behaviour (NYET, PING, flow control, transfers of many packets, MPS 8 / 16 / 32) has its own sequences
// in usb_bulk_sequence_lib.sv.
// ============================================================================

// EP1 IN and OUT bulk, MPS 64 (FS) / 512 (HS).  mps_override gives the FS MPS variants.
class usb_bulk_seq_test extends usb_pl_seq_test;
  `uvm_component_utils(usb_bulk_seq_test)
  function new(string name = "usb_bulk_seq_test", uvm_component parent = null);
    super.new(name, parent);
    dev_addr = 7'd1; delivery_ep = 1;
    hs_intr_mps = 512;                      // the sequences take their MPS from intr_mps()
    allow_nyet  = 1;                        // HS: an OUT packet answered NYET was accepted
  endfunction
  function int unsigned bulk_mps();
    if (mps_override != 0) return mps_override;
    return (speed() == 2'b10) ? 512 : 64;
  endfunction
  // bulk endpoint, buffer for many packets unless depth says otherwise
  function void cfg_bulk(int unsigned ep, bit is_in, int unsigned depth = 0);
    int unsigned m = bulk_mps();
    int unsigned d = (depth != 0) ? depth : ((16 * m < 4096) ? 4096 : 16 * m);
    ep_m.configure_ep(ep, is_in, EP_BULK, m, d);
  endfunction
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);
    cfg_bulk(1, 1'b0);
  endfunction
endclass

// ---- IN ------------------------------------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_in_basic_test, intr_in_basic_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_nak_test, intr_in_nak_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_toggle_test, intr_in_toggle_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_no_ack_retry_test, intr_in_no_ack_retry_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_short_packet_test, intr_in_short_packet_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_max_packet_test, intr_in_max_packet_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_crc16_check_test, intr_in_crc16_check_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_transfer_test, bulk_in_transfer_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_in_size_sweep_test, bulk_in_size_sweep_sequence, usb_bulk_seq_test)
endclass

// ---- OUT -----------------------------------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_out_basic_test, intr_out_basic_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_nak_retry_test, intr_out_nak_retry_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    super.configure_ep_model();
    ep_m.set_nak_tokens(1, 0, 3);          // NAK the first 3 OUT tokens of EP1
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_duplicate_test, intr_out_duplicate_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_wrong_toggle_test, xfer_out_wrong_toggle_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_crc_error_test, intr_out_crc_error_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_oversize_test, intr_out_oversize_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_zero_length_test, intr_out_zero_length_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_max_packet_test, intr_out_max_packet_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_truncated_packet_test, intr_out_truncated_packet_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_transfer_test, bulk_out_transfer_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_out_size_sweep_test, bulk_out_size_sweep_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// one packet of room: the second OUT packet is NAKed until the application reads
`USB_SEQ_TEST_BEGIN(bulk_out_nospace_test, bulk_out_nospace_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);
    cfg_bulk(1, 1'b0, bulk_mps());
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// ---- flow control, high speed (NYET / PING) ---------------------------------------------------------------------------------
// room for two packets: the second is answered NYET, PING gets NAK until the buffer is drained
`USB_SEQ_TEST_BEGIN(bulk_hs_ping_nyet_test, bulk_ping_nyet_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);
    cfg_bulk(1, 1'b0, (speed() == 2'b10) ? 1024 : 0);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_hs_nyet_ping_timing_test, bulk_ping_timing_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);
    cfg_bulk(1, 1'b0, (speed() == 2'b10) ? 1024 : 0);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// ---- MPS 8 / 16 / 32 (FS) --------------------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_mps8_test, bulk_mps_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    mps_override = 8;                       // FS only: configure_ep() accepts MPS 8 / 16 / 32 / 64 for bulk
    super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_mps16_test, bulk_mps_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    mps_override = 16;                       // FS only: configure_ep() accepts MPS 8 / 16 / 32 / 64 for bulk
    super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_mps32_test, bulk_mps_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    mps_override = 32;                       // FS only: configure_ep() accepts MPS 8 / 16 / 32 / 64 for bulk
    super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// ---- halt, addressing, errors, reset ------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_endpoint_stall_test, intr_endpoint_stall_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_halt_clear_toggle_reset_test, intr_halt_clear_toggle_reset_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_wrong_address_endpoint_test, intr_wrong_address_endpoint_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_token_crc5_error_test, intr_token_crc5_error_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_reset_mid_transfer_test, intr_reset_mid_transfer_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// ---- several endpoints ---------------------------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_multi_endpoint_test, intr_multi_endpoint_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);                      // EP1 IN
    cfg_bulk(2, 1'b1);                      // EP2 IN
    cfg_bulk(3, 1'b0);                      // EP3 OUT, EP4 stays unconfigured
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    delivery_ep = 3; check_delivery = 1;
  endfunction
endclass

// EP1 IN and EP2 OUT used alternately between SOFs
`USB_SEQ_TEST_BEGIN(bulk_in_out_interleave_test, bulk_in_out_interleave_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    cfg_bulk(1, 1'b1);
    cfg_bulk(2, 1'b0);
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    delivery_ep = 2; check_delivery = 1;
  endfunction
endclass

// endpoints 1 .. 15, IN and OUT
`USB_SEQ_TEST_BEGIN(bulk_all_endpoints_test, bulk_all_endpoints_sequence, usb_bulk_seq_test)
  virtual function void configure_ep_model();
    for (int e = 1; e <= 15; e++) begin cfg_bulk(e, 1'b1); cfg_bulk(e, 1'b0); end
  endfunction
endclass

// ---- timing --------------------------------------------------------------------------------------------------------------------------
`USB_SEQ_TEST_BEGIN(bulk_back_to_back_test, intr_back_to_back_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_max_gap_test, intr_max_gap_sequence, usb_bulk_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(bulk_host_timeout_edge_test, intr_host_timeout_edge_sequence, usb_bulk_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(bulk_phy_backpressure_test, intr_phy_backpressure_sequence, usb_bulk_seq_test)
endclass
