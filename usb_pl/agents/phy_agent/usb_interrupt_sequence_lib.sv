// ============================================================================
// usb_interrupt_sequence_lib.sv
// USB 2.0 interrupt-endpoint host sequences for the protocol-layer testbench.
//
// Include after usb_seq_common.sv.
//
// Conventions
//  * The test configures the endpoints in the endpoint model (configure_ep) and
//    sets the function address. IN endpoint data is queued BY THE SEQUENCE through
//    tgt.host_in_data(), so the sequence is the single source of the expected data.
//  * Endpoint 1 is the interrupt IN endpoint and endpoint 1 (OUT direction) the
//    interrupt OUT endpoint unless a sequence says otherwise.
//  * OUT packets that the DUT ACKed are recorded in exp_out; the test compares
//    them with what the endpoint model really received.
//  * MPS: LS 8, FS 64, HS hs_intr_mps (default 1024, +HS_INT_MPS=<n> overrides).
// ============================================================================

class usb_intr_base_sequence extends usb_pl_seq_base;
  `uvm_object_utils(usb_intr_base_sequence)

  function new(string name = "usb_intr_base_sequence");
    super.new(name);
    ep_num = 4'd1;
    mps_from_speed = 1'b0;
  endfunction

  // Queue one IN packet on endpoint ep through the endpoint model.
  protected function void queue_in(input bit [3:0] ep, input byte unsigned d[]);
    if (tgt == null) begin
      `uvm_error("INTR", "tgt bridge not set: cannot queue IN data")
      return;
    end
    tgt.host_in_data(ep, d);
  endfunction

  protected function bit [7:0] pid_of_toggle(input bit t);
    return t ? PID_DATA1 : PID_DATA0;
  endfunction

  // Poll an IN endpoint once and check the DATA PID and payload.
  protected task poll_expect_data(input bit [3:0] ep, input bit [7:0] exp_pid,
                                  input byte unsigned exp_payload[], input bit ack,
                                  input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_in(ep, ack, 1'b1, rsp, kind);
    check_data_rsp(tag, rsp, kind, exp_pid, exp_payload);
  endtask

  protected task poll_expect_nak(input bit [3:0] ep, input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_in(ep, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_NAK)
      `uvm_error(tag, $sformatf("expected NAK, got %s", kind.name()))
  endtask

  protected task poll_expect_stall(input bit [3:0] ep, input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_in(ep, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_STALL)
      `uvm_error(tag, $sformatf("expected STALL, got %s", kind.name()))
  endtask

  // OUT transaction that must be ACKed. The packet is recorded as delivered.
  protected task out_expect_ack(input bit [3:0] ep, input bit [7:0] pid,
                                input byte unsigned d[], input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_out(ep, pid, d, 1'b1, rsp, kind);
    if (kind != RSP_ACK && !(allow_nyet && kind == RSP_NYET && spd() == 2'b10))
      `uvm_error(tag, $sformatf("expected ACK, got %s", kind.name()))
    else
      exp_out.push_back(d);
  endtask

  // OUT transaction answered ACK but discarded by the endpoint (duplicate / wrong toggle).
  protected task out_expect_ack_discard(input bit [3:0] ep, input bit [7:0] pid,
                                        input byte unsigned d[], input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_out(ep, pid, d, 1'b1, rsp, kind);
    if (kind != RSP_ACK && !(allow_nyet && kind == RSP_NYET && spd() == 2'b10))
      `uvm_error(tag, $sformatf("expected ACK for the discarded packet, got %s", kind.name()))
  endtask

  protected task out_expect_stall(input bit [3:0] ep, input byte unsigned d[], input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_out(ep, PID_DATA0, d, 1'b1, rsp, kind);
    if (kind != RSP_STALL)
      `uvm_error(tag, $sformatf("expected STALL, got %s", kind.name()))
  endtask
endclass

// ---- #23 basic IN poll ----------------------------------------------------------
class intr_in_basic_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_basic_sequence)
  function new(string name = "intr_in_basic_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'h11);
    queue_in(ep_num, p);
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR_IN_BASIC");
    poll_expect_nak(ep_num, "INTR_IN_BASIC after the packet was consumed");
  endtask
endclass

// ---- #24 NAK while no data is queued --------------------------------------------
class intr_in_nak_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_nak_sequence)
  function new(string name = "intr_in_nak_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    repeat (3) poll_expect_nak(ep_num, "INTR_IN_NAK (no data)");
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'h22);
    queue_in(ep_num, p);
    // NAK must not have moved the toggle: first data packet is still DATA0
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR_IN_NAK data after NAK");
  endtask
endclass

// ---- #25 toggle across polls ------------------------------------------------------
class intr_in_toggle_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_toggle_sequence)
  function new(string name = "intr_in_toggle_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[4][];
    bit t;
    int unsigned n;
    n = (intr_mps() < 4) ? intr_mps() : 4;
    for (int i = 0; i < 4; i++) begin
      usb_make_pattern(p[i], n, 8'h30 + 8'h10 * i);
      queue_in(ep_num, p[i]);
    end
    t = 0;
    for (int i = 0; i < 4; i++) begin
      poll_expect_data(ep_num, pid_of_toggle(t), p[i], 1'b1, $sformatf("INTR_IN_TOGGLE poll %0d", i));
      t = ~t;
    end
    // a NAK must not move the toggle either
    poll_expect_nak(ep_num, "INTR_IN_TOGGLE NAK");
    usb_make_pattern(p[0], n, 8'h77);
    queue_in(ep_num, p[0]);
    poll_expect_data(ep_num, pid_of_toggle(t), p[0], 1'b1, "INTR_IN_TOGGLE after NAK");
  endtask
endclass

// ---- #26 missing host ACK -> identical retransmission ----------------------------
class intr_in_no_ack_retry_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_no_ack_retry_sequence)
  function new(string name = "intr_in_no_ack_retry_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[];
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h40);
    usb_make_pattern(b, n, 8'h50);
    queue_in(ep_num, a);
    queue_in(ep_num, b);
    poll_expect_data(ep_num, PID_DATA0, a, 1'b0, "INTR_NOACK first poll (no ACK sent)");
    poll_expect_data(ep_num, PID_DATA0, a, 1'b0, "INTR_NOACK retransmission 1 (no ACK sent)");
    poll_expect_data(ep_num, PID_DATA0, a, 1'b1, "INTR_NOACK retransmission 2 (ACKed)");
    poll_expect_data(ep_num, PID_DATA1, b, 1'b1, "INTR_NOACK next packet");
  endtask
endclass

// ---- #27 short packets -------------------------------------------------------------
class intr_in_short_packet_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_short_packet_sequence)
  function new(string name = "intr_in_short_packet_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned lens[$];
    byte unsigned p[];
    bit t;
    lens = '{1};
    if (intr_mps() > 3) lens.push_back(3);
    if (intr_mps() > 2) lens.push_back(intr_mps() - 1);
    t = 0;
    foreach (lens[k]) begin
      usb_make_pattern(p, lens[k], 8'h60 + k);
      queue_in(ep_num, p);
      poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_SHORT len=%0d", lens[k]));
      t = ~t;
    end
    poll_expect_nak(ep_num, "INTR_SHORT no extra data");
  endtask
endclass

// ---- #28 basic OUT -------------------------------------------------------------------
class intr_out_basic_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_basic_sequence)
  function new(string name = "intr_out_basic_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'h81);
    out_expect_ack(ep_num, PID_DATA0, p, "INTR_OUT_BASIC");
  endtask
endclass

// ---- #29 NAK then retry --------------------------------------------------------------
// Needs ep_m.nak_out_tokens = 3 (set by the test).
class intr_out_nak_retry_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_nak_retry_sequence)
  function new(string name = "intr_out_nak_retry_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[], q[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    int unsigned tries;
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'hA1);
    usb_make_pattern(q, (intr_mps() < 8) ? intr_mps() : 8, 8'hB1);
    tries = 0;
    do begin
      host_out(ep_num, PID_DATA0, p, 1'b1, rsp, kind);      // identical PID and payload each time
      tries++;
    end while (kind == RSP_NAK && tries < 10);
    if (kind != RSP_ACK) `uvm_error("INTR_OUT_NAK", $sformatf("never ACKed, last response %s", kind.name()))
    else exp_out.push_back(p);
    if (nak_count < 1)
      `uvm_error("INTR_OUT_NAK", "no NAK seen. Did the test set ep_m.nak_out_tokens?")
    // the NAKs must not have moved the toggle: DATA1 is next
    out_expect_ack(ep_num, PID_DATA1, q, "INTR_OUT_NAK next packet");
  endtask
endclass

// ---- #30 duplicate OUT (includes the DATA0/DATA1/DATA0 toggle alternation) -----------
class intr_out_duplicate_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_duplicate_sequence)
  function new(string name = "intr_out_duplicate_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], c[];
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h10);
    usb_make_pattern(b, n, 8'h20);
    usb_make_pattern(c, n, 8'h30);
    out_expect_ack(ep_num, PID_DATA0, a, "INTR_OUT_DUP A");
    out_expect_ack(ep_num, PID_DATA1, b, "INTR_OUT_DUP B");
    out_expect_ack(ep_num, PID_DATA0, c, "INTR_OUT_DUP C");
    // repeat of C with the same PID: ACK, no second delivery
    out_expect_ack_discard(ep_num, PID_DATA0, c, "INTR_OUT_DUP duplicate of C");
    // and the sequence continues with the right PID
    out_expect_ack(ep_num, PID_DATA1, a, "INTR_OUT_DUP after duplicate");
  endtask
endclass

// ---- #31 bad CRC16 on OUT data ------------------------------------------------------
class intr_out_crc_error_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_crc_error_sequence)
  function new(string name = "intr_out_crc_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'hC1);
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, p, 16'h0001);
    expect_silence("INTR_OUT_CRC bad CRC16");
    out_expect_ack(ep_num, PID_DATA0, p, "INTR_OUT_CRC retry with a valid CRC16");
  endtask
endclass

// ---- #32 MPS+1 on OUT ------------------------------------------------------------------
class intr_out_oversize_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_oversize_sequence)
  function new(string name = "intr_out_oversize_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned big[], ok[];
    phy_rsp rsp; bit got;
    usb_make_pattern(big, intr_mps() + 1, 8'h00);
    usb_make_pattern(ok, (intr_mps() < 8) ? intr_mps() : 8, 8'hD1);
    send_token_packet(PID_OUT, dev_addr, ep_num);
    if (tgt != null) tgt.host_corrupt_data();      // the DUT drops it: the endpoint model must not count it as a packet
    send_data_packet(PID_DATA0, big);
    response_timeout_cycles = response_timeout;
    wait_optional_response(rsp, got);
    if (got && rsp.bytes.size() == 1 && rsp.get_pid() == PID_ACK)
      `uvm_error("INTR_OUT_OVERSIZE", "DUT ACKed a packet longer than the endpoint MPS")
    else if (got)
      `uvm_warning("INTR_OUT_OVERSIZE", $sformatf("DUT answered with PID %02h (policy to confirm)", rsp.get_pid()))
    else
      `uvm_info("INTR_OUT_OVERSIZE", "oversized packet got no handshake", UVM_LOW)
    // the toggle must not have moved: DATA0 is still the expected PID
    out_expect_ack(ep_num, PID_DATA0, ok, "INTR_OUT_OVERSIZE following valid packet");
  endtask
endclass

// ---- #33 endpoint halted ---------------------------------------------------------------
class intr_endpoint_stall_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_endpoint_stall_sequence)
  function new(string name = "intr_endpoint_stall_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    if (tgt == null) begin `uvm_error("INTR_STALL", "tgt bridge not set"); return; end
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'hE1);
    tgt.host_halt(ep_num, 1'b1, 1'b1);
    tgt.host_halt(ep_num, 1'b0, 1'b1);
    poll_expect_stall(ep_num, "INTR_STALL IN");
    out_expect_stall(ep_num, p, "INTR_STALL OUT");
    poll_expect_stall(ep_num, "INTR_STALL IN again (still halted)");
    // clear halt (stands in for CLEAR_FEATURE) and check recovery
    tgt.host_halt(ep_num, 1'b1, 1'b0);
    tgt.host_halt(ep_num, 1'b0, 1'b0);
    queue_in(ep_num, p);
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR_STALL IN after clear");
    out_expect_ack(ep_num, PID_DATA0, p, "INTR_STALL OUT after clear");
  endtask
endclass

// ---- #34 wrong address / wrong endpoint ---------------------------------------------------
// The DUT filters foreign addresses (device_address is driven by ep_model); unconfigured endpoints are disabled via endpoint_enable.
class intr_wrong_address_endpoint_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_wrong_address_endpoint_sequence)
  function new(string name = "intr_wrong_address_endpoint_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [6:0] bad;
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'hF1);
    queue_in(ep_num, p);
    bad = dev_addr + 7'd1;
    send_token_packet(PID_IN, bad, ep_num);
    expect_silence("INTR wrong address IN");
    send_token_packet(PID_OUT, bad, ep_num);
    send_data_packet(PID_DATA0, p);
    expect_silence("INTR wrong address OUT");
    send_token_packet(PID_IN, dev_addr, 4'd2);          // endpoint 2 is not configured
    expect_silence("INTR wrong endpoint IN");
    send_token_packet(PID_OUT, dev_addr, 4'd2);
    send_data_packet(PID_DATA0, p);
    expect_silence("INTR wrong endpoint OUT");
    // the endpoint is untouched: first valid poll still returns DATA0 with the queued data
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR correct token after the wrong ones");
    out_expect_ack(ep_num, PID_DATA0, p, "INTR OUT after the wrong ones");
  endtask
endclass

// ---- #35 polling interval ----------------------------------------------------------------------
// SOFs mark (micro)frames; the endpoint is polled every `interval` frames. The DUT does not
// schedule polls, so this checks that SOF traffic and idle frames in between leave the
// endpoint state alone.
class intr_poll_interval_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_poll_interval_sequence)
  int unsigned interval    = 2;       // frames (LS/FS) or microframes (HS) between polls
  int unsigned frame_idle  = 0;       // clocks per (micro)frame; 0 = real length (LS/FS 1 ms, HS 125 us). +FRAME_CLKS=n overrides
  int unsigned n_polls     = 4;
  function new(string name = "intr_poll_interval_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] frame;
    bit t;
    int unsigned polls;
    if (spd() == 2'b00) begin
      `uvm_info("INTR_POLL", "low speed has no SOF in this testbench; poll cadence only", UVM_LOW)
    end
    t = 0; polls = 0; frame = 11'd0;
    if (frame_idle == 0) frame_idle = frame_clks;
    void'($value$plusargs("FRAME_CLKS=%d", frame_idle));
    for (int unsigned f = 0; f < interval * n_polls + 1; f++) begin
      real t_frame = $realtime / 1ns;
      if (spd() != 2'b00) begin send_sof_packet(frame); end
      frame++;
      if (f % interval == 0 && polls < n_polls) begin
        usb_make_pattern(p, 4, 8'h90 + polls);
        queue_in(ep_num, p);
        poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_POLL poll %0d", polls));
        t = ~t; polls++;
      end
      idle_until(t_frame, frame_idle);
    end
    poll_expect_nak(ep_num, "INTR_POLL no data left");
  endtask
endclass

// ---- #36 HS high bandwidth (optional) -------------------------------------------------------------
// The test configures the endpoint with configure_hs_periodic(ep, IN, EP_INT, mps, hb_trans).
class intr_hs_high_bandwidth_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_hs_high_bandwidth_sequence)
  int unsigned hb_trans = 2;          // transactions per microframe (1..3)
  int unsigned microframes = 2;
  bit          full_size = 0;         // 1: every packet is a full maximum-size packet, 0: 16 bytes
  function new(string name = "intr_hs_high_bandwidth_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf;
    bit t;
    int unsigned n, cnt;
    if (spd() != 2'b10) begin
      `uvm_info("INTR_HB", "high-bandwidth interrupt exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    n = full_size ? intr_mps() : ((intr_mps() < 16) ? intr_mps() : 16);
    t = 0; cnt = 0; mf = 11'd0;
    for (int unsigned m = 0; m < microframes; m++) begin
      real t_mf = $realtime / 1ns;
      send_sof_packet(mf); mf++;
      for (int unsigned k = 0; k < hb_trans; k++) begin
        usb_make_pattern(p, n, 8'h10 * cnt);
        queue_in(ep_num, p);
        poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_HB mf%0d trans%0d", m, k));
        t = ~t; cnt++;
      end
      idle_until(t_mf, frame_clks);          // next SOF one microframe (125 us) after this one
    end
  endtask
endclass

// ---- HS high bandwidth, NAK inside a microframe (5.9.1) ------------------------------------------------------------------
// Microframe 0: only hb_trans-1 packets are available, the next poll is NAKed and the host stops for this period.
// Microframe 1: all hb_trans packets. Microframe 2: nothing available, the first poll is NAKed. The data toggle
// carries on across the NAKs.
class intr_hs_high_bandwidth_nak_sequence extends intr_hs_high_bandwidth_sequence;
  `uvm_object_utils(intr_hs_high_bandwidth_nak_sequence)
  function new(string name = "intr_hs_high_bandwidth_nak_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf;
    bit t;
    int unsigned n, cnt, nd;
    if (spd() != 2'b10) begin
      `uvm_info("INTR_HB", "high-bandwidth interrupt exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    n = full_size ? intr_mps() : ((intr_mps() < 16) ? intr_mps() : 16);
    t = 0; cnt = 0; mf = 11'd0;
    for (int unsigned m = 0; m < 3; m++) begin
      real t_mf = $realtime / 1ns;
      send_sof_packet(mf); mf++;
      nd = (m == 0) ? hb_trans - 1 : (m == 1) ? hb_trans : 0;
      for (int unsigned k = 0; k < nd; k++) begin
        usb_make_pattern(p, n, 8'h10 * cnt);
        queue_in(ep_num, p);
        poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_HB_NAK mf%0d trans%0d", m, k));
        t = ~t; cnt++;
      end
      if (nd < hb_trans) poll_expect_nak(ep_num, $sformatf("INTR_HB_NAK mf%0d no data", m));
      idle_until(t_mf, frame_clks);
    end
  endtask
endclass

// ---- HS high bandwidth, the host ACK is lost: immediate retry inside the same microframe (5.9.1) -------------------
// Per microframe: the first packet is not ACKed and comes again (same PID and bytes), then it is ACKed; the other
// hb_trans-2 packets follow. Total transactions per microframe = hb_trans.
class intr_hs_high_bandwidth_retry_sequence extends intr_hs_high_bandwidth_sequence;
  `uvm_object_utils(intr_hs_high_bandwidth_retry_sequence)
  function new(string name = "intr_hs_high_bandwidth_retry_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf;
    bit t;
    int unsigned n, cnt;
    if (spd() != 2'b10) begin
      `uvm_info("INTR_HB", "high-bandwidth interrupt exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    if (hb_trans < 2) begin `uvm_error("INTR_HB", "the retry test needs hb_trans >= 2"); return; end
    n = full_size ? intr_mps() : ((intr_mps() < 16) ? intr_mps() : 16);
    t = 0; cnt = 0; mf = 11'd0;
    for (int unsigned m = 0; m < microframes; m++) begin
      real t_mf = $realtime / 1ns;
      send_sof_packet(mf); mf++;
      for (int unsigned k = 0; k < hb_trans - 1; k++) begin
        usb_make_pattern(p, n, 8'h10 * cnt);
        queue_in(ep_num, p);
        if (k == 0) begin
          poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b0, $sformatf("INTR_HB_RETRY mf%0d no ACK", m));
          poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_HB_RETRY mf%0d retry ACKed", m));
        end
        else poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_HB_RETRY mf%0d trans%0d", m, k));
        t = ~t; cnt++;
      end
      idle_until(t_mf, frame_clks);
    end
  endtask
endclass

// ---- HS high bandwidth OUT: hb_trans packets per microframe, normal DATA0/DATA1 toggle (5.9.1) ------------------------
class intr_hs_high_bandwidth_out_sequence extends intr_hs_high_bandwidth_sequence;
  `uvm_object_utils(intr_hs_high_bandwidth_out_sequence)
  function new(string name = "intr_hs_high_bandwidth_out_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf;
    bit t;
    int unsigned n, cnt;
    if (spd() != 2'b10) begin
      `uvm_info("INTR_HB", "high-bandwidth interrupt exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    n = full_size ? intr_mps() : ((intr_mps() < 16) ? intr_mps() : 16);
    t = 0; cnt = 0; mf = 11'd0;
    for (int unsigned m = 0; m < microframes; m++) begin
      real t_mf = $realtime / 1ns;
      send_sof_packet(mf); mf++;
      for (int unsigned k = 0; k < hb_trans; k++) begin
        usb_make_pattern(p, n, 8'h10 * cnt);
        out_expect_ack(ep_num, pid_of_toggle(t), p, $sformatf("INTR_HB_OUT mf%0d trans%0d", m, k));
        t = ~t; cnt++;
      end
      if (tgt != null) tgt.host_drain_out(ep_num);       // the application reads the microframe's data
      idle_until(t_mf, frame_clks);
    end
  endtask
endclass

// ============================================================================
// Added tests
// ============================================================================

// ---- IN packet of exactly MPS bytes -----------------------------------------------------------
class intr_in_max_packet_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_max_packet_sequence)
  function new(string name = "intr_in_max_packet_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, intr_mps(), 8'h00);
    queue_in(ep_num, p);
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR_IN_MAX");
    poll_expect_nak(ep_num, "INTR_IN_MAX nothing left");
  endtask
endclass

// ---- IN with send_zlp on an interrupt endpoint ------------------------------------------------------
// send_zlp is honoured by the DUT for control endpoints only. On an interrupt endpoint the DUT must
// ignore it: with no data available it answers NAK. The endpoint model drives send_zlp while a
// zero-length packet is at the head of the queue.
class intr_in_zlp_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_zlp_sequence)
  function new(string name = "intr_in_zlp_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned z[];
    z = new[0];
    queue_in(ep_num, z);
    poll_expect_nak(ep_num, "INTR_IN_ZLP send_zlp ignored on interrupt, NAK (1)");
    poll_expect_nak(ep_num, "INTR_IN_ZLP send_zlp ignored on interrupt, NAK (2)");
  endtask
endclass

// ---- OUT zero-length packet ------------------------------------------------------------------------
class intr_out_zero_length_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_zero_length_sequence)
  function new(string name = "intr_out_zero_length_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned z[];
    z = new[0];
    out_expect_ack(ep_num, PID_DATA0, z, "INTR_OUT_ZLP DATA0");
    out_expect_ack(ep_num, PID_DATA1, z, "INTR_OUT_ZLP DATA1");
  endtask
endclass

// ---- OUT packet of exactly MPS bytes ----------------------------------------------------------------
class intr_out_max_packet_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_max_packet_sequence)
  function new(string name = "intr_out_max_packet_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, intr_mps(), 8'h00);
    out_expect_ack(ep_num, PID_DATA0, p, "INTR_OUT_MAX");
  endtask
endclass

// ---- token CRC5 error ---------------------------------------------------------------------------------
class intr_token_crc5_error_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_token_crc5_error_sequence)
  function new(string name = "intr_token_crc5_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, (intr_mps() < 8) ? intr_mps() : 8, 8'h2A);
    queue_in(ep_num, p);
    send_token_packet_ex(PID_IN, dev_addr, ep_num, 5'h01);
    expect_silence("INTR IN token with bad CRC5");
    send_token_packet_ex(PID_OUT, dev_addr, ep_num, 5'h08);
    send_data_packet(PID_DATA0, p);
    expect_silence("INTR OUT token with bad CRC5 + DATA0");
    poll_expect_data(ep_num, PID_DATA0, p, 1'b1, "INTR valid IN after bad tokens");
    out_expect_ack(ep_num, PID_DATA0, p, "INTR valid OUT after bad tokens");
  endtask
endclass

// ---- halt clear resets the toggle ------------------------------------------------------------------------
// One packet is ACKed first, so the next PID would be DATA1 (IN) or DATA1 expected (OUT).
// After halt and clear the toggle is back at DATA0.
class intr_halt_clear_toggle_reset_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_halt_clear_toggle_reset_sequence)
  function new(string name = "intr_halt_clear_toggle_reset_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[];
    int unsigned n;
    if (tgt == null) begin `uvm_error("INTR_HALT", "tgt bridge not set"); return; end
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h01);
    usb_make_pattern(b, n, 8'h02);
    // IN direction
    queue_in(ep_num, a);
    poll_expect_data(ep_num, PID_DATA0, a, 1'b1, "INTR_HALT IN first");        // next would be DATA1
    tgt.host_halt(ep_num, 1'b1, 1'b1);
    poll_expect_stall(ep_num, "INTR_HALT IN halted");
    tgt.host_halt(ep_num, 1'b1, 1'b0);                                           // clear halt: toggle -> DATA0
    queue_in(ep_num, b);
    poll_expect_data(ep_num, PID_DATA0, b, 1'b1, "INTR_HALT IN after clear (toggle reset)");
    // OUT direction
    out_expect_ack(ep_num, PID_DATA0, a, "INTR_HALT OUT first");                 // next expected DATA1
    tgt.host_halt(ep_num, 1'b0, 1'b1);
    out_expect_stall(ep_num, a, "INTR_HALT OUT halted");
    tgt.host_halt(ep_num, 1'b0, 1'b0);
    out_expect_ack(ep_num, PID_DATA0, b, "INTR_HALT OUT after clear (DATA0 accepted again)");
  endtask
endclass

// ---- several interrupt endpoints ---------------------------------------------------------------------------
// The test configures EP1 IN, EP2 IN, EP3 OUT. EP4 is left unconfigured.
class intr_multi_endpoint_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_multi_endpoint_sequence)
  function new(string name = "intr_multi_endpoint_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a1[], a2[], b1[], b2[], o[];
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a1, n, 8'h10);  usb_make_pattern(b1, n, 8'h18);
    usb_make_pattern(a2, n, 8'h20);  usb_make_pattern(b2, n, 8'h28);
    usb_make_pattern(o,  n, 8'h30);
    queue_in(4'd1, a1); queue_in(4'd1, b1);
    queue_in(4'd2, a2); queue_in(4'd2, b2);
    poll_expect_data(4'd1, PID_DATA0, a1, 1'b1, "INTR_MULTI EP1 #1");
    poll_expect_data(4'd2, PID_DATA0, a2, 1'b1, "INTR_MULTI EP2 #1");
    out_expect_ack(4'd3, PID_DATA0, o, "INTR_MULTI EP3 OUT #1");
    poll_expect_data(4'd1, PID_DATA1, b1, 1'b1, "INTR_MULTI EP1 #2");
    out_expect_ack(4'd3, PID_DATA1, o, "INTR_MULTI EP3 OUT #2");
    poll_expect_data(4'd2, PID_DATA1, b2, 1'b1, "INTR_MULTI EP2 #2");
    send_token_packet(PID_IN, dev_addr, 4'd4);
    expect_silence("INTR_MULTI unconfigured EP4");
  endtask
endclass

// ---- CRC16 of interrupt IN data ----------------------------------------------------------------------------
class intr_in_crc16_check_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_in_crc16_check_sequence)
  function new(string name = "intr_in_crc16_check_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned pat[$][];
    byte unsigned p[];
    bit t;
    usb_make_pattern(p, 1, 8'h5A);                  pat.push_back(p);
    usb_make_pattern(p, 8 < intr_mps() ? 8 : intr_mps(), 8'h00, 8'h00); pat.push_back(p);
    usb_make_pattern(p, 8 < intr_mps() ? 8 : intr_mps(), 8'hFF, 8'h00); pat.push_back(p);
    usb_make_pattern(p, intr_mps(), 8'h00, 8'h01);  pat.push_back(p);
    t = 0;
    foreach (pat[k]) begin
      queue_in(ep_num, pat[k]);
      // host_in() checks the CRC16 two ways (TB model and the spec residual 800D)
      poll_expect_data(ep_num, pid_of_toggle(t), pat[k], 1'b1, $sformatf("INTR_CRC16 pattern %0d", k));
      t = ~t;
    end
  endtask
endclass

// ---- OUT packet aborted by the PHY -----------------------------------------------------------------------------
class intr_out_truncated_packet_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_out_truncated_packet_sequence)
  function new(string name = "intr_out_truncated_packet_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    if (n < 4) n = intr_mps();
    usb_make_pattern(p, n, 8'h3C);
    // cut after PID + 3 data bytes (or earlier if the packet is shorter)
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, p, 16'h0000, 8'h00, (n > 3) ? 4 : 2);
    expect_silence("INTR_OUT_TRUNC aborted packet");
    // same PID again: the toggle was not moved, the full packet is accepted once
    out_expect_ack(ep_num, PID_DATA0, p, "INTR_OUT_TRUNC resend");
  endtask
endclass

// ---- reset while an interrupt transfer is pending ------------------------------------------------------------------
class intr_reset_mid_transfer_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_reset_mid_transfer_sequence)
  function new(string name = "intr_reset_mid_transfer_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], o[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h01);
    usb_make_pattern(b, n, 8'h02);
    usb_make_pattern(o, n, 8'h03);

    // Case A: IN data packet sent, ACK still pending, reset
    queue_in(ep_num, a);
    poll_expect_data(ep_num, PID_DATA0, a, 1'b0, "INTR_RST IN before reset (no ACK)");
    pulse_reset();
    flush_responses();
    queue_in(ep_num, b);
    poll_expect_data(ep_num, PID_DATA0, b, 1'b1, "INTR_RST IN after reset (toggle is DATA0 again)");

    // Case B: one OUT packet accepted (next expected DATA1), then reset in the middle of the next one
    out_expect_ack(ep_num, PID_DATA0, o, "INTR_RST OUT before reset");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA1, o, 16'h0000, 8'h00, 3);
    pulse_reset();
    flush_responses();
    exp_out.delete();                       // everything before the reset is gone
    out_expect_ack(ep_num, PID_DATA0, o, "INTR_RST OUT after reset (DATA0 accepted)");
  endtask
endclass

// ---- back-to-back transactions ---------------------------------------------------------------------------------------
class intr_back_to_back_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_back_to_back_sequence)
  function new(string name = "intr_back_to_back_sequence"); super.new(name); gap_mode = GAP_MIN; endfunction
  virtual task body();
    byte unsigned in_p[6][];
    byte unsigned o0[], o1[];
    int unsigned lens[6];
    bit t;
    lens[0] = 1; lens[1] = intr_mps(); lens[2] = 3; lens[3] = (intr_mps() < 5) ? intr_mps() : 5;
    lens[4] = 1; lens[5] = intr_mps();
    for (int i = 0; i < 6; i++) usb_make_pattern(in_p[i], lens[i], 8'h10 * (i + 1));
    usb_make_pattern(o0, (intr_mps() < 8) ? intr_mps() : 8, 8'hA0);
    usb_make_pattern(o1, (intr_mps() < 8) ? intr_mps() : 8, 8'hB0);

    // four IN packets back to back, a NAK poll, two more, then two OUT packets
    for (int i = 0; i < 4; i++) queue_in(ep_num, in_p[i]);
    t = 0;
    for (int i = 0; i < 4; i++) begin
      poll_expect_data(ep_num, pid_of_toggle(t), in_p[i], 1'b1, $sformatf("INTR_B2B IN %0d", i));
      t = ~t;
    end
    poll_expect_nak(ep_num, "INTR_B2B NAK poll");
    queue_in(ep_num, in_p[4]);
    queue_in(ep_num, in_p[5]);
    for (int i = 4; i < 6; i++) begin
      poll_expect_data(ep_num, pid_of_toggle(t), in_p[i], 1'b1, $sformatf("INTR_B2B IN %0d", i));
      t = ~t;
    end
    out_expect_ack(ep_num, PID_DATA0, o0, "INTR_B2B OUT 0");
    out_expect_ack(ep_num, PID_DATA1, o1, "INTR_B2B OUT 1");
  endtask
endclass

// ============================================================================
// Timing edge cases (USB 2.0 7.1.18, 8.7.2)
// ============================================================================

// ---- host timeout edge: DATA / ACK just inside and just past the device timeout ---------------
class intr_host_timeout_edge_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_host_timeout_edge_sequence)
  function new(string name = "intr_host_timeout_edge_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], c[], o0[], o1[];
    phy_rsp r1; usb_rsp_kind_e k1;
    int unsigned n;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h11);  usb_make_pattern(b, n, 8'h22);  usb_make_pattern(c, n, 8'h33);
    usb_make_pattern(o0, n, 8'h81); usb_make_pattern(o1, n, 8'h91);
    queue_in(ep_num, a); queue_in(ep_num, b); queue_in(ep_num, c);

    // IN: ACK just inside the timeout is accepted (toggle advances, next packet)
    edge_in_ack(ep_num, 1'b1, r1, k1);
    check_data_rsp("INTR_EDGE IN, ACK just inside the timeout", r1, k1, PID_DATA0, a);
    // IN: ACK after the upper limit is ignored (the same packet comes again)
    edge_in_ack(ep_num, 1'b0, r1, k1);
    check_data_rsp("INTR_EDGE IN, second packet", r1, k1, PID_DATA1, b);
    poll_expect_data(ep_num, PID_DATA1, b, 1'b1, "INTR_EDGE retransmission after the late ACK");
    poll_expect_data(ep_num, PID_DATA0, c, 1'b1, "INTR_EDGE next packet after the retransmission");

    // OUT: DATA just inside the timeout after the token is ACKed
    edge_out_data(ep_num, PID_DATA0, o0, 1'b1);
    expect_handshake(PID_ACK, "INTR_EDGE OUT DATA just inside the timeout");
    exp_out.push_back(o0);
    // OUT: DATA after the upper limit is ignored, the retry is ACKed
    edge_out_data(ep_num, PID_DATA1, o1, 1'b0);
    expect_silence("INTR_EDGE OUT DATA after the upper device timeout");
    out_expect_ack(ep_num, PID_DATA1, o1, "INTR_EDGE OUT retry");
  endtask
endclass

// ---- largest legal host gap (the smallest is intr_back_to_back_sequence) -------------------------
class intr_max_gap_sequence extends intr_in_toggle_sequence;
  `uvm_object_utils(intr_max_gap_sequence)
  function new(string name = "intr_max_gap_sequence"); super.new(name); gap_mode = GAP_MAX; endfunction
  virtual task body();
    byte unsigned o0[], o1[];
    int unsigned n;
    super.body();                                      // IN polls with toggle, NAK, more data
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(o0, n, 8'hC1); usb_make_pattern(o1, n, 8'hD1);
    out_expect_ack(ep_num, PID_DATA0, o0, "INTR_MAXGAP OUT 0");
    out_expect_ack(ep_num, PID_DATA1, o1, "INTR_MAXGAP OUT 1");
  endtask
endclass

// ---- PHY back-pressure on the DUT TX path (see ctrl_phy_backpressure_sequence) ------------------
class intr_phy_backpressure_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_phy_backpressure_sequence)
  function new(string name = "intr_phy_backpressure_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned ph[2];
    byte unsigned p[];
    bit t;
    int unsigned n;
    ph[0] = (clks_per_bit_x8 / 4 < 2) ? 2 : clks_per_bit_x8 / 4;     // 2 bit times
    ph[1] = (clks_per_bit_x8     < 4) ? 4 : clks_per_bit_x8;         // 1 byte time
    n = (intr_mps() < 32) ? intr_mps() : 32;
    t = 0;
    foreach (ph[i]) begin
      stall_set(ph[i]);
      for (int k = 0; k < 3; k++) begin
        usb_make_pattern(p, n, 8'h10 * (3 * i + k + 1));
        queue_in(ep_num, p);
        poll_expect_data(ep_num, pid_of_toggle(t), p, 1'b1, $sformatf("INTR_STALL phase %0d poll %0d", i, k));
        t = ~t;
      end
      poll_expect_nak(ep_num, $sformatf("INTR_STALL phase %0d NAK", i));
      stall_restore();
    end
  endtask
endclass

// ============================================================================
// Round 9: packet sizes, halt with data pending, no NYET on interrupt OUT
// (USB 2.0 5.7.3, 8.5.4, 8.5.1)
// ============================================================================

// ---- every packet length up to the maximum packet size ---------------------------------------------------------------
// LS / FS: every length 1 .. MPS (8 / 64). HS (MPS up to 1024): the interesting lengths and MPS itself.
class intr_sweep_base_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_sweep_base_sequence)
  function new(string name = "intr_sweep_base_sequence"); super.new(name); endfunction
  protected function void intr_sweep_lengths(output int unsigned l[$], input bit with_zero);
    int unsigned mps = intr_mps();
    l.delete();
    if (with_zero) l.push_back(0);
    if (mps <= 64) begin
      for (int unsigned i = 1; i <= mps; i++) l.push_back(i);
    end
    else begin
      int unsigned pick[$] = '{1,2,3,4,5,7,8,9,15,16,17,31,32,33,63,64,65,127,128,129,255,256,257,511,512,513,1023};
      foreach (pick[i]) if (pick[i] < mps) l.push_back(pick[i]);
      l.push_back(mps);
    end
  endfunction
endclass

class intr_in_size_sweep_sequence extends intr_sweep_base_sequence;
  `uvm_object_utils(intr_in_size_sweep_sequence)
  function new(string name = "intr_in_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned d[];
    bit t = 0;
    intr_sweep_lengths(l, 1'b0);
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'(i * 7));
      queue_in(ep_num, d);
      poll_expect_data(ep_num, pid_of_toggle(t), d, 1'b1, $sformatf("INTR_IN_SWEEP len=%0d", l[i]));
      t = ~t;
    end
    poll_expect_nak(ep_num, "INTR_IN_SWEEP nothing left");
  endtask
endclass

class intr_out_size_sweep_sequence extends intr_sweep_base_sequence;
  `uvm_object_utils(intr_out_size_sweep_sequence)
  function new(string name = "intr_out_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned d[];
    bit t = 0;
    intr_sweep_lengths(l, 1'b1);
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'(i * 5));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("INTR_OUT_SWEEP len=%0d", l[i]));
      t = ~t;
    end
  endtask
endclass

// ---- maximum packet size 8 / 16 / 32: the test sets mps_override ------------------------------------------------------
class intr_mps_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_mps_sequence)
  function new(string name = "intr_mps_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned m = intr_mps();
    int unsigned l[$];
    byte unsigned d[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    bit t = 0;
    l = '{m, m - 1, 1, m};
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'h40 + 8'(i));
      queue_in(ep_num, d);
      poll_expect_data(ep_num, pid_of_toggle(t), d, 1'b1, $sformatf("INTR_MPS%0d IN len=%0d", m, l[i]));
      t = ~t;
    end
    t = 0;
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'h80 + 8'(i));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("INTR_MPS%0d OUT len=%0d", m, l[i]));
      t = ~t;
    end
    d = new[m + 1];                       // one byte more than this MPS: not acknowledged, not delivered
    foreach (d[i]) d[i] = 8'(i);
    host_out(ep_num, pid_of_toggle(t), d, 1'b1, rsp, kind);
    if (kind == RSP_ACK || kind == RSP_NYET)
      `uvm_error("INTR_MPS", $sformatf("packet longer than MPS was answered %s", kind.name()))
  endtask
endclass

// ---- halted endpoint with data waiting: STALL wins, the data survives, the toggle restarts (8.5.4, 9.4.5) ------------
class intr_halt_with_data_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_halt_with_data_sequence)
  function new(string name = "intr_halt_with_data_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[];
    int unsigned n;
    if (tgt == null) begin `uvm_error("INTR_HALT_DATA", "tgt bridge not set"); return; end
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(a, n, 8'h11);
    usb_make_pattern(b, n, 8'h22);
    queue_in(ep_num, a);
    poll_expect_data(ep_num, PID_DATA0, a, 1'b1, "INTR_HALT_DATA first packet");     // next would be DATA1
    queue_in(ep_num, b);                                                              // data is waiting ...
    tgt.host_halt(ep_num, 1'b1, 1'b1);                                                // ... and the endpoint is halted
    poll_expect_stall(ep_num, "INTR_HALT_DATA STALL 1");
    poll_expect_stall(ep_num, "INTR_HALT_DATA STALL 2");
    tgt.host_halt(ep_num, 1'b1, 1'b0);                                                // ClearFeature(ENDPOINT_HALT): toggle -> DATA0
    poll_expect_data(ep_num, PID_DATA0, b, 1'b1, "INTR_HALT_DATA waiting data after the halt, toggle reset");
    poll_expect_nak(ep_num, "INTR_HALT_DATA nothing left");
  endtask
endclass

// ---- HS interrupt OUT never answers NYET (NYET is for bulk and control only, 8.5.1) -------------------------------
// The test makes the endpoint model drive endpoint_nyet = 1 for the whole run. Every packet must still be ACKed.
class intr_hs_out_no_nyet_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(intr_hs_out_no_nyet_sequence)
  function new(string name = "intr_hs_out_no_nyet_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned d[];
    bit t = 0;
    if (spd() != 2'b10) begin
      `uvm_info("INTR_NYET", "NYET exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    for (int unsigned i = 0; i < 4; i++) begin
      usb_make_pattern(d, (i == 3) ? 1 : ((intr_mps() < 64) ? intr_mps() : 64), 8'h30 + 8'(i));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("INTR_NYET packet %0d (ACK, never NYET)", i));
      t = ~t;
    end
  endtask
endclass
