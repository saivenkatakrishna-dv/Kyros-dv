// ============================================================================
// usb_pl_seq_tests.sv
// Tests for the control and interrupt sequence libraries.
//
// Compile order:
//   usb_packet_sequence_lib.sv, usb_seq_common.sv, usb_control_sequence_lib.sv,
//   usb_interrupt_sequence_lib.sv, ep_model package, usb_pl_base_test.sv, this file.
//
// The five verified tests (ctrl_no_data / in_basic / out_basic / in_multi_pkt /
// out_multi_pkt) stay in usb_pl_base_test.sv and are not touched.
//
// Every test here does the same three things, so only what is different is written
// per test:
//   configure_ep_model() : endpoint types, MPS, NAK / STALL knobs of ep_model
//   configure_seq()      : optional sequence fields
//   check_delivery       : compare what the model really received with what the
//                          sequence says the DUT ACKed
// ============================================================================

typedef class usb_out_collector;

// ---- bridge: sequence -> ep_model ----------------------------------------------
class usb_ep_bridge extends usb_tgt_listener;
  ep_model m;
  usb_out_collector col;                // cleared on reset, like the sequence's exp_out
  function new(ep_model m);
    this.m = m;
  endfunction

  virtual function void host_token(bit [6:0] addr, bit [3:0] ep, bit [3:0] pid);
    if (pid == PID_OUT || pid == PID_IN || pid == PID_SETUP || pid == PID_PING)
      m.set_target_full(ep, usb_pid_e'(pid), addr);
  endfunction

  virtual function void host_in_data(bit [3:0] ep, byte unsigned data[]);
    bit [7:0] q[$];
    foreach (data[i]) q.push_back(data[i]);
    if (ep == 0) m.preload_control_in(q);
    else         m.queue_in_data(ep, q);
  endfunction

  virtual function void host_halt(bit [3:0] ep, bit is_in, bit halt);
    m.set_halt(ep, is_in, halt);
  endfunction

  virtual function void host_corrupt_data();
    m.corrupt_next_data = 1;
  endfunction

  virtual function void host_late_ack();
    m.ignore_next_ack = 1;
  endfunction

  virtual function void host_force_space(int v);
    m.force_space = v;
  endfunction

  virtual function void host_drain_out(bit [3:0] ep);
    m.drain_out_ep(ep);
  endfunction

  // rst_n is a net, so it is forced by hierarchical path. Default usb_pl_top.rst_n,
  // override with +RST_PATH=<path to the net that feeds the DUT reset>.
  virtual function void host_rst(bit level);
  string path = "usb_pl_top.rst_n";
  void'($value$plusargs("RST_PATH=%s", path));
  if (!level) begin
    if (col != null) col.pkts.delete();   // packets accepted before the reset are gone
    if (!uvm_hdl_deposit(path, 0))
      `uvm_error("RESET", $sformatf("uvm_hdl_deposit failed on '%s' (set +RST_PATH)", path))
  end
  else begin
    if (!uvm_hdl_deposit(path, 1))
      `uvm_error("RESET", $sformatf("uvm_hdl_deposit failed on '%s'", path))
  end
  endfunction
endclass

// ---- collects every OUT packet the model accepted -----------------------------------------
// Taken from ep_model.ap_out, so the check does not depend on auto_drain or on the buffer
// being emptied by anyone else.
class usb_out_collector extends uvm_subscriber #(ep_pkt);
  `uvm_component_utils(usb_out_collector)
  ep_pkt pkts[$];                       // private copies of every accepted OUT packet
  event  added;                         // triggered for every collected packet
  function new(string name = "usb_out_collector", uvm_component parent = null);
    super.new(name, parent);
  endfunction
  virtual function void write(ep_pkt t);
    ep_pkt c = new("out_copy");
    c.ep = t.ep; c.pid = t.pid; c.is_in = t.is_in; c.is_setup = t.is_setup;
    foreach (t.data[i]) c.data.push_back(t.data[i]);
    pkts.push_back(c);
    ->added;
    `uvm_info("OUT_COL", $sformatf("ep%0d OUT packet collected, %0d bytes", t.ep, t.data.size()), UVM_LOW)
  endfunction
endclass

// ---- common test base ---------------------------------------------------------------
class usb_pl_seq_test extends usb_pl_base_test;
  `uvm_component_utils(usb_pl_seq_test)

  ep_model      ep_m;
  usb_out_collector out_col;
  usb_ep_bridge bridge;
  bit [6:0]     dev_addr       = 7'd1;     // same address as the verified control tests
  bit           check_delivery = 0;
  int unsigned  delivery_ep    = 0;
  int unsigned  delivery_wait_ns = 200000;  // longest wait for the last OUT payload after the sequence ends
  int unsigned  hs_intr_mps    = 1024;     // +HS_INT_MPS=<n> overrides
  int unsigned  mps_override   = 0;        // != 0: endpoint MPS for this test (bulk MPS variants), also given to the sequence
  bit           allow_nyet     = 0;        // HS bulk: OUT answered NYET counts as accepted

  function new(string name = "usb_pl_seq_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction

  virtual function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    out_col = usb_out_collector::type_id::create("out_col", this);
  endfunction

  virtual function void connect_phase(uvm_phase phase);
    super.connect_phase(phase);
    env.ep.ep_m.ap_out.connect(out_col.analysis_export);
  endfunction

  // ---- hooks overridden by the generated tests --------------------------------------
  virtual function usb_pl_seq_base create_seq();
    return null;
  endfunction
  virtual function void configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
  endfunction
  virtual function void pick_address();      // runs first: a test may change dev_addr
  endfunction

  // ---- helpers ----------------------------------------------------------------------------
  function bit [1:0] speed();
    return env.phy.sqr.vif.speed;
  endfunction

  // Clocks one byte takes on the wire (8 bit times; 1 when +PHY_BYTE_PACING=0).
  function int unsigned byte_period();
    real bit_ns; int unsigned n; int unsigned en;
    case (speed())
      2'b00:   bit_ns = 1000.0 / 1.5;
      2'b10:   bit_ns = 1000.0 / 480.0;
      default: bit_ns = 1000.0 / 12.0;
    endcase
    n = int'($floor(8.0 * bit_ns * env.phy.sqr.vif.clk_mhz / 1000.0 + 0.5));
    en = 1;
    void'($value$plusargs("PHY_BYTE_PACING=%d", en));
    if (en == 0 || n < 1) n = 1;
    return n;
  endfunction

  protected task wait_speed_known();
    int unsigned n = 0;
    while (!(speed() === 2'b00 || speed() === 2'b01 || speed() === 2'b10)) begin
      @(posedge env.phy.sqr.vif.clk);
      if (++n > 100000) `uvm_fatal(get_type_name(), "speed never became valid")
    end
  endtask

  // Interrupt endpoint with the speed-dependent MPS (mps = 0) and a buffer for many packets.
  function void cfg_int(int unsigned ep, bit is_in, int unsigned mps = 0);
    int unsigned m = (mps != 0) ? mps : usb_intr_mps_for_speed(speed(), hs_intr_mps);
    int unsigned d = 16 * m;
    if (d < 4096) d = 4096;
    ep_m.configure_ep(ep, is_in, EP_INT, m, d);
  endfunction

  // Compare the OUT packets the model accepted (ap_out) with the ones the sequence expects.
  // Control endpoint: zero-length packets are ignored, the status-stage ZLP is not tracked.
  // The DUT streams the payload of the last packet on payload_out after it has sent the ACK, so it can still be
  // streaming when the sequence ends (at HS 64 bytes take 64 clocks). The check therefore waits until all
  // expected packets have arrived, or for at most delivery_wait_ns.
  protected function void collected_pkts(output ep_pkt got[$]);
    got.delete();
    foreach (out_col.pkts[i])
      if (out_col.pkts[i].ep == delivery_ep && (delivery_ep != 0 || out_col.pkts[i].data.size() != 0))
        got.push_back(out_col.pkts[i]);
  endfunction

  protected task check_out_delivery(usb_pl_seq_base s);
    ep_pkt got[$];
    byte unsigned e[$][];
    foreach (s.exp_out[i])
      if (delivery_ep != 0 || s.exp_out[i].size() != 0) e.push_back(s.exp_out[i]);
    collected_pkts(got);
    if (got.size() < e.size()) begin
      fork
        begin
          forever begin
            @(out_col.added);
            collected_pkts(got);
            if (got.size() >= e.size()) break;
          end
        end
        #(delivery_wait_ns * 1ns);
      join_any
      disable fork;
    end
    collected_pkts(got);
    if (got.size() != e.size())
      `uvm_error("DELIVERY", $sformatf("ep%0d: model accepted %0d OUT packets, sequence expects %0d (collector saw %0d packets on all endpoints)",
                                       delivery_ep, got.size(), e.size(), out_col.pkts.size()))
    for (int i = 0; i < ((got.size() < e.size()) ? got.size() : e.size()); i++) begin
      bit same = (got[i].data.size() == e[i].size());
      if (same) foreach (e[i][k]) if (got[i].data[k] !== e[i][k]) same = 0;
      if (!same)
        `uvm_error("DELIVERY", $sformatf("ep%0d packet %0d differs (model %0d bytes, expected %0d bytes)",
                                         delivery_ep, i, got[i].data.size(), e[i].size()))
    end
  endtask

  virtual task run_phase(uvm_phase phase);
    usb_pl_seq_base s;
    phase.raise_objection(this);
    phase.phase_done.set_drain_time(this, 100);
    void'($value$plusargs("HS_INT_MPS=%d", hs_intr_mps));

    pick_address();
    ep_m = env.ep.ep_m;                      // same handle the verified tests use
    bridge = new(ep_m);
    bridge.col = out_col;
    wait_speed_known();
    ep_m.set_func_addr(dev_addr);
    configure_ep_model();

    s = create_seq();
    if (s == null) `uvm_fatal(get_type_name(), "create_seq() returned null")
    s.dev_addr       = dev_addr;
    s.tgt            = bridge;
    s.hs_intr_mps    = hs_intr_mps;
    s.mps_override   = mps_override;
    s.allow_nyet     = allow_nyet;
    configure_seq(s);
    s.start(env.phy.sqr);

    if (check_delivery) check_out_delivery(s);
    phase.drop_objection(this);
  endtask
endclass

// ---- test generation macros ------------------------------------------------------------------
// A test is: begin macro, optional overrides, `endclass`.
`define USB_SEQ_TEST_BEGIN(NAME, SEQ, BASE) \
class NAME extends BASE; \
  `uvm_component_utils(NAME) \
  function new(string name = `"NAME`", uvm_component parent = null); \
    super.new(name, parent); \
  endfunction \
  virtual function usb_pl_seq_base create_seq(); \
    SEQ s = SEQ::type_id::create("seq"); \
    return s; \
  endfunction

// Control tests: address 1 like the verified tests, EP0 exists after reset.
class usb_ctrl_seq_test extends usb_pl_seq_test;
  `uvm_component_utils(usb_ctrl_seq_test)
  function new(string name = "usb_ctrl_seq_test", uvm_component parent = null);
    super.new(name, parent);
    dev_addr = 7'd1; delivery_ep = 0;
  endfunction
endclass

// Interrupt tests: address 1, EP1 IN and OUT interrupt endpoints by default.
class usb_intr_seq_test extends usb_pl_seq_test;
  `uvm_component_utils(usb_intr_seq_test)
  function new(string name = "usb_intr_seq_test", uvm_component parent = null);
    super.new(name, parent);
    dev_addr = 7'd1; delivery_ep = 1;
  endfunction
  virtual function void configure_ep_model();
    cfg_int(1, 1'b1);
    cfg_int(1, 1'b0);
  endfunction
endclass

// HS high-bandwidth interrupt endpoint (5.9.1): hb_n transactions per microframe (1..3). The endpoint model gets the
// count and the DUT input transaction_per_frame gets hb_n - 1. A test sets the fields in hb_params().
class usb_intr_hb_test extends usb_intr_seq_test;
  `uvm_component_utils(usb_intr_hb_test)
  int unsigned hb_n    = 2;      // transactions per microframe
  bit          hb_full = 0;      // full-size packets instead of 16 bytes
  bit          hb_out  = 0;      // OUT endpoint instead of IN
  function new(string name = "usb_intr_hb_test", uvm_component parent = null);
    super.new(name, parent);
  endfunction
  virtual function void hb_params();
  endfunction
  virtual function void configure_ep_model();
    hb_params();
    if (speed() == 2'b10) begin
      ep_m.configure_hs_periodic(1, !hb_out, EP_INT, usb_intr_mps_for_speed(speed(), hs_intr_mps), hb_n);
      ep_m.trans_per_frame = 2'(hb_n - 1);          // 0: 1 transaction, 1: 2, 2: 3
    end
    else super.configure_ep_model();
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    intr_hs_high_bandwidth_sequence h;
    if ($cast(h, s)) begin h.hb_trans = hb_n; h.full_size = hb_full; end
    check_delivery = hb_out;
  endfunction
endclass

// ============================================================================
// CONTROL TESTS (the five verified ones are in usb_pl_base_test.sv)
// ============================================================================

// Default smoke test (the run scripts use it when TEST is not given): one control read.
`USB_SEQ_TEST_BEGIN(usb_pl_test, ctrl_in_basic_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_short_pkt_test, ctrl_in_short_pkt_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_zlp_test, ctrl_in_zlp_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_zlp_after_full_test, ctrl_in_zlp_after_full_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_exact_mps_test, ctrl_in_exact_mps_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_multi_mps_test, ctrl_in_multi_mps_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_exact_mps_test, ctrl_out_exact_mps_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_multi_mps_test, ctrl_out_multi_mps_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_zero_length_test, ctrl_out_zero_length_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_toggle_test, ctrl_in_toggle_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_toggle_test, ctrl_out_toggle_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_nak_retry_test, ctrl_in_nak_retry_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.set_nak_tokens(0, 3, 0);          // NAK the first 3 IN tokens of EP0
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_nak_retry_test, ctrl_out_nak_retry_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.set_nak_tokens(0, 0, 3);          // NAK the first 3 OUT tokens of EP0
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_no_ack_test, ctrl_in_no_ack_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_duplicate_out_test, ctrl_duplicate_out_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_setup_crc_error_test, ctrl_setup_crc_error_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_data_crc_error_test, ctrl_data_crc_error_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_invalid_setup_length_test, ctrl_invalid_setup_length_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_stall_data_stage_test, ctrl_stall_data_stage_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.stall_ep0_after_setup = 1;        // one shot
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_stall_status_stage_test, ctrl_stall_status_stage_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    ep_m.stall_ep0_after_setup = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_new_setup_test, ctrl_new_setup_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_back_to_back_test, ctrl_back_to_back_sequence, usb_ctrl_seq_test)
  // the sequence starts with SET_ADDRESS, so the device must still be at address 0
  virtual function void pick_address();
    dev_addr = 7'd0;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_status_out_ack_timing_test, ctrl_in_status_out_ack_timing_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_wlength_less_than_data_test, ctrl_in_wlength_less_than_data_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_wrong_address_test, ctrl_wrong_address_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_token_crc5_error_test, ctrl_token_crc5_error_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_pid_check_error_test, ctrl_pid_check_error_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_setup_wrong_data_pid_test, ctrl_setup_wrong_data_pid_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_phy_error_flag_test, ctrl_phy_error_flag_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_truncated_packet_abort_test, ctrl_truncated_packet_abort_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_response_turnaround_test, ctrl_response_turnaround_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_host_timeout_test, ctrl_host_timeout_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_sof_interleave_test, ctrl_sof_interleave_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_reset_mid_transfer_test, ctrl_reset_mid_transfer_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_in_crc16_check_test, ctrl_in_crc16_check_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_wrong_toggle_test, ctrl_out_wrong_toggle_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_oversize_test, ctrl_out_oversize_sequence, usb_ctrl_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_intr_interleave_test, ctrl_intr_interleave_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    cfg_int(1, 1'b1);                      // EP1 interrupt IN, polled between EP0 packets
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(ctrl_out_hs_ping_nyet_test, ctrl_out_hs_ping_nyet_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) ep_m.configure_ep(0, 1'b0, EP_CTRL, 64, 128);   // two-packet buffer -> NYET
  endfunction
endclass

// ============================================================================
// INTERRUPT TESTS
// ============================================================================

`USB_SEQ_TEST_BEGIN(intr_in_basic_test, intr_in_basic_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_nak_test, intr_in_nak_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_toggle_test, intr_in_toggle_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_no_ack_retry_test, intr_in_no_ack_retry_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_short_packet_test, intr_in_short_packet_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_out_basic_test, intr_out_basic_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_out_nak_retry_test, intr_out_nak_retry_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    super.configure_ep_model();
    ep_m.set_nak_tokens(1, 0, 3);          // NAK the first 3 OUT tokens of EP1
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_out_duplicate_test, intr_out_duplicate_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_out_crc_error_test, intr_out_crc_error_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_out_oversize_test, intr_out_oversize_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_endpoint_stall_test, intr_endpoint_stall_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_wrong_address_endpoint_test, intr_wrong_address_endpoint_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_poll_interval_test, intr_poll_interval_sequence, usb_intr_seq_test)
endclass

// 2 transactions per microframe, 16-byte packets, HS only (the sequence skips itself at LS/FS)
`USB_SEQ_TEST_BEGIN(intr_hs_high_bandwidth_test, intr_hs_high_bandwidth_sequence, usb_intr_hb_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_max_packet_test, intr_in_max_packet_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_in_zlp_test, intr_in_zlp_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_out_zero_length_test, intr_out_zero_length_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_out_max_packet_test, intr_out_max_packet_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_token_crc5_error_test, intr_token_crc5_error_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_halt_clear_toggle_reset_test, intr_halt_clear_toggle_reset_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_multi_endpoint_test, intr_multi_endpoint_sequence, usb_intr_seq_test)
  virtual function void configure_ep_model();
    cfg_int(1, 1'b1);                      // EP1 IN
    cfg_int(2, 1'b1);                      // EP2 IN
    cfg_int(3, 1'b0);                      // EP3 OUT, EP4 stays unconfigured
  endfunction
  virtual function void configure_seq(usb_pl_seq_base s);
    delivery_ep = 3; check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_in_crc16_check_test, intr_in_crc16_check_sequence, usb_intr_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_out_truncated_packet_test, intr_out_truncated_packet_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_reset_mid_transfer_test, intr_reset_mid_transfer_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

`USB_SEQ_TEST_BEGIN(intr_back_to_back_test, intr_back_to_back_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// ============================================================================
// TIMING EDGE CASES
// ============================================================================

// DATA / ACK just inside and just past the device timeout (16 .. 18 bit times LS/FS, 736 .. 816 HS)
`USB_SEQ_TEST_BEGIN(ctrl_host_timeout_edge_test, ctrl_host_timeout_edge_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_host_timeout_edge_test, intr_host_timeout_edge_sequence, usb_intr_seq_test)
endclass

// smallest / largest legal host gap
`USB_SEQ_TEST_BEGIN(ctrl_min_gap_test, ctrl_min_gap_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(ctrl_max_gap_test, ctrl_max_gap_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_max_gap_test, intr_max_gap_sequence, usb_intr_seq_test)
  virtual function void configure_seq(usb_pl_seq_base s);
    check_delivery = 1;
  endfunction
endclass

// PHY back-pressure: tx_byte_ready stalls after every byte
`USB_SEQ_TEST_BEGIN(ctrl_phy_backpressure_test, ctrl_phy_backpressure_sequence, usb_ctrl_seq_test)
endclass

`USB_SEQ_TEST_BEGIN(intr_phy_backpressure_test, intr_phy_backpressure_sequence, usb_intr_seq_test)
endclass

// HS: NYET / PING responses in the high-speed window with the smallest, typical and largest host gap
`USB_SEQ_TEST_BEGIN(ctrl_hs_nyet_ping_timing_test, ctrl_hs_nyet_ping_timing_sequence, usb_ctrl_seq_test)
  virtual function void configure_ep_model();
    if (speed() == 2'b10) ep_m.configure_ep(0, 1'b0, EP_CTRL, 64, 128);   // two-packet buffer -> NYET
  endfunction
endclass

