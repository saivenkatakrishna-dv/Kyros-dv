// ============================================================================
// usb_bulk_sequence_lib.sv
// USB 2.0 bulk endpoint host sequences (FS and HS; low speed has no bulk).
//
// Include after usb_interrupt_sequence_lib.sv.  Most bulk tests run the interrupt sequences on a bulk endpoint
// (same IN / OUT / toggle / NAK / STALL rules, 5.8 and 8.5.2); this file holds what is specific to bulk:
//   transfers of many packets, the size sweep, MPS 8 / 16 / 32, flow control with NYET and PING (8.5.1),
//   a full buffer (NAK), several endpoints at once and the wrong-toggle rule.
// Endpoint 1 is the bulk IN / OUT endpoint unless a sequence says otherwise; MPS comes from intr_mps()
// (FS 64, HS 512 -- the test sets hs_intr_mps = 512, or mps_override for the MPS variants).
// ============================================================================

class usb_bulk_base_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(usb_bulk_base_sequence)
  function new(string name = "usb_bulk_base_sequence");
    super.new(name);
    ep_num = 4'd1;
  endfunction

  function int unsigned bulk_mps();
    return intr_mps();
  endfunction

  // PING (high speed): returns what the DUT answered
  protected task ping_kind(input bit [3:0] ep, output usb_rsp_kind_e kind);
    phy_rsp rsp; bit got;
    send_token_packet(PID_PING, dev_addr, ep);
    get_device_response(rsp, got);
    kind = got ? classify(rsp) : RSP_NONE;
  endtask

  protected task ping_expect(input bit [3:0] ep, input usb_rsp_kind_e exp, input string tag);
    usb_rsp_kind_e k;
    ping_kind(ep, k);
    if (k != exp) `uvm_error(tag, $sformatf("PING: expected %s, got %s", exp.name(), k.name()))
  endtask

  // packet lengths used by the size sweeps: every length at FS (MPS 64), the interesting ones at HS (MPS 512)
  protected function void sweep_lengths(output int unsigned l[$], input bit with_zero);
    int unsigned mps = bulk_mps();
    l.delete();
    if (with_zero) l.push_back(0);
    if (mps <= 64) begin
      for (int unsigned i = 1; i <= mps; i++) l.push_back(i);
    end
    else begin
      int unsigned pick[$] = '{1,2,3,4,5,7,8,9,15,16,17,31,32,33,63,64,65,127,128,129,255,256,257,383,448,509,510,511};
      foreach (pick[i]) if (pick[i] < mps) l.push_back(pick[i]);
      l.push_back(mps);
    end
  endfunction
endclass

// ---- a transfer of many packets: full packets, then a short one (5.8.3) ---------------------------------------------
class bulk_in_transfer_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_in_transfer_sequence)
  int unsigned full_pkts = 7;
  function new(string name = "bulk_in_transfer_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[$][];
    byte unsigned d[];
    bit t = 0;
    for (int unsigned i = 0; i <= full_pkts; i++) begin
      usb_make_pattern(d, (i < full_pkts) ? bulk_mps() : bulk_mps() / 2 + 1, 8'h20 + 8'(i));
      p.push_back(d);
      queue_in(ep_num, d);
    end
    foreach (p[i]) begin
      poll_expect_data(ep_num, pid_of_toggle(t), p[i], 1'b1, $sformatf("BULK_IN_XFER packet %0d", i));
      t = ~t;
    end
    poll_expect_nak(ep_num, "BULK_IN_XFER nothing left after the short packet");
  endtask
endclass

class bulk_out_transfer_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_out_transfer_sequence)
  int unsigned full_pkts = 7;
  function new(string name = "bulk_out_transfer_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned d[];
    bit t = 0;
    for (int unsigned i = 0; i <= full_pkts; i++) begin
      usb_make_pattern(d, (i < full_pkts) ? bulk_mps() : bulk_mps() / 2 + 1, 8'hA0 + 8'(i));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("BULK_OUT_XFER packet %0d", i));
      t = ~t;
    end
    d = new[0];                                          // a transfer that is a multiple of MPS ends with a zero-length packet
    out_expect_ack(ep_num, pid_of_toggle(t), d, "BULK_OUT_XFER terminating zero-length packet");
  endtask
endclass

// ---- every packet length ----------------------------------------------------------------------------------------------
class bulk_in_size_sweep_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_in_size_sweep_sequence)
  function new(string name = "bulk_in_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned d[];
    bit t = 0;
    sweep_lengths(l, 1'b0);
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'(i * 7));
      queue_in(ep_num, d);
      poll_expect_data(ep_num, pid_of_toggle(t), d, 1'b1, $sformatf("BULK_IN_SWEEP len=%0d", l[i]));
      t = ~t;
    end
  endtask
endclass

class bulk_out_size_sweep_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_out_size_sweep_sequence)
  function new(string name = "bulk_out_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned d[];
    bit t = 0;
    sweep_lengths(l, 1'b1);
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'(i * 5));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("BULK_OUT_SWEEP len=%0d", l[i]));
      t = ~t;
    end
  endtask
endclass

// ---- the three FS maximum packet sizes below 64 (8, 16, 32); the test sets mps_override ---------------------
class bulk_mps_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_mps_sequence)
  function new(string name = "bulk_mps_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned m = bulk_mps();
    int unsigned l[$];
    byte unsigned d[];
    bit t = 0;
    l = '{m, m - 1, 1, m};
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'h40 + 8'(i));
      queue_in(ep_num, d);
      poll_expect_data(ep_num, pid_of_toggle(t), d, 1'b1, $sformatf("BULK_MPS%0d IN len=%0d", m, l[i]));
      t = ~t;
    end
    t = 0;
    foreach (l[i]) begin
      usb_make_pattern(d, l[i], 8'h80 + 8'(i));
      out_expect_ack(ep_num, pid_of_toggle(t), d, $sformatf("BULK_MPS%0d OUT len=%0d", m, l[i]));
      t = ~t;
    end
    d = new[m + 1];                                      // one byte more than this MPS is babble
    foreach (d[i]) d[i] = 8'(i);
    out_expect_babble(d, "BULK_MPS OUT MPS+1");
  endtask
  // longer than the endpoint MPS: not acknowledged, not delivered
  protected task out_expect_babble(input byte unsigned d[], input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_out(ep_num, PID_DATA0, d, 1'b1, rsp, kind);
    if (kind == RSP_ACK || kind == RSP_NYET)
      `uvm_error(tag, $sformatf("packet longer than MPS was answered %s", kind.name()))
  endtask
endclass

// ---- OUT with the wrong data toggle: ACK, data discarded (8.6.4) -------------------------------------------------
class xfer_out_wrong_toggle_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(xfer_out_wrong_toggle_sequence)
  function new(string name = "xfer_out_wrong_toggle_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], c[];
    int unsigned n = (bulk_mps() < 8) ? bulk_mps() : 8;
    usb_make_pattern(a, n, 8'h11); usb_make_pattern(b, n, 8'h22); usb_make_pattern(c, n, 8'h33);
    out_expect_ack_discard(ep_num, PID_DATA1, a, "WRONG_TOGGLE first packet carries DATA1 (DATA0 expected)");
    out_expect_ack(ep_num, PID_DATA0, a, "WRONG_TOGGLE DATA0 accepted");
    out_expect_ack_discard(ep_num, PID_DATA0, b, "WRONG_TOGGLE DATA0 again (DATA1 expected)");
    out_expect_ack(ep_num, PID_DATA1, b, "WRONG_TOGGLE DATA1 accepted");
    out_expect_ack(ep_num, PID_DATA0, c, "WRONG_TOGGLE DATA0 accepted");
  endtask
endclass

// ---- HS flow control: NYET, PING (8.5.1) ------------------------------------------------------------------------------
// The test gives the OUT endpoint room for two packets: the second one is answered NYET, PING gets NAK until the
// application empties the buffer, then ACK.
class bulk_ping_nyet_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_ping_nyet_sequence)
  function new(string name = "bulk_ping_nyet_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p1[], p2[], p3[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    if (spd() != 2'b10) begin
      `uvm_info("BULK_PING", "PING / NYET exist only at high speed; test skipped", UVM_LOW)
      return;
    end
    usb_make_pattern(p1, bulk_mps(), 8'h00);
    usb_make_pattern(p2, bulk_mps(), 8'h40);
    usb_make_pattern(p3, 100,        8'h80);
    ping_expect(ep_num, RSP_ACK, "BULK_PING empty buffer");
    host_out(ep_num, PID_DATA0, p1, 1'b1, rsp, kind);
    if (kind != RSP_ACK) `uvm_error("BULK_PING", $sformatf("packet 1: expected ACK, got %s", kind.name()))
    else exp_out.push_back(p1);
    host_out(ep_num, PID_DATA1, p2, 1'b1, rsp, kind);
    if (kind != RSP_NYET) `uvm_error("BULK_PING", $sformatf("packet 2: expected NYET (accepted, no room for another), got %s", kind.name()))
    else exp_out.push_back(p2);
    ping_expect(ep_num, RSP_NAK, "BULK_PING full buffer");
    ping_expect(ep_num, RSP_NAK, "BULK_PING full buffer, again");
    if (tgt != null) tgt.host_drain_out(ep_num);
    ping_expect(ep_num, RSP_ACK, "BULK_PING after the buffer was drained");
    host_out(ep_num, PID_DATA0, p3, 1'b1, rsp, kind);
    if (kind != RSP_ACK && kind != RSP_NYET) `uvm_error("BULK_PING", $sformatf("packet 3: expected ACK or NYET, got %s", kind.name()))
    else exp_out.push_back(p3);
  endtask
endclass

// the PING / NYET flow with the smallest, typical and largest host gap and the response-time watcher on
class bulk_ping_timing_sequence extends bulk_ping_nyet_sequence;
  `uvm_object_utils(bulk_ping_timing_sequence)
  function new(string name = "bulk_ping_timing_sequence"); super.new(name); endfunction
  virtual task body();
    if (spd() != 2'b10) begin
      `uvm_info("BULK_PING", "PING / NYET exist only at high speed; test skipped", UVM_LOW)
      return;
    end
    fork : ta_bulk
      turnaround_watcher();
    join_none
    ta_check_en = 1;
    for (int i = 0; i < 3; i++) begin
      gap_mode = (i == 0) ? GAP_TYP : (i == 1) ? GAP_MIN : GAP_MAX;
      timing_init();
      super.body();
      if (tgt != null) tgt.host_drain_out(ep_num);
    end
    ta_check_en = 0;
    disable ta_bulk;
  endtask
endclass

// ---- full buffer: NAK until the application reads (8.5.2) --------------------------------------------------------
// The endpoint is made full with host_force_space(0) after packet 1 (not with a one-packet buffer: the DUT passes the payload
// on while the packet is received, so the model's space already drops during packet 1 and the DUT would NAK it).
class bulk_out_nospace_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_out_nospace_sequence)
  function new(string name = "bulk_out_nospace_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p1[], p2[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    usb_make_pattern(p1, bulk_mps(), 8'h10);
    usb_make_pattern(p2, bulk_mps(), 8'h50);
    host_out(ep_num, PID_DATA0, p1, 1'b1, rsp, kind);
    if (kind != RSP_ACK && kind != RSP_NYET) `uvm_error("BULK_FULL", $sformatf("packet 1: expected ACK or NYET, got %s", kind.name()))
    else exp_out.push_back(p1);
    if (tgt != null) tgt.host_force_space(0);               // the buffer is full
    repeat (3) begin
      host_out(ep_num, PID_DATA1, p2, 1'b1, rsp, kind);
      if (kind != RSP_NAK) `uvm_error("BULK_FULL", $sformatf("buffer full: expected NAK, got %s", kind.name()))
    end
    if (tgt != null) begin tgt.host_drain_out(ep_num); tgt.host_force_space(-1); end   // the application reads, room again
    host_out(ep_num, PID_DATA1, p2, 1'b1, rsp, kind);
    if (kind != RSP_ACK && kind != RSP_NYET) `uvm_error("BULK_FULL", $sformatf("retry after the drain: expected ACK or NYET, got %s", kind.name()))
    else exp_out.push_back(p2);
  endtask
endclass

// ---- IN and OUT endpoints used alternately with SOFs in between (EP1 IN, EP2 OUT) --------------------------------
class bulk_in_out_interleave_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_in_out_interleave_sequence)
  function new(string name = "bulk_in_out_interleave_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], o[];
    bit ti = 0, to = 0;
    bit [10:0] frame = 11'd100;
    int unsigned n = (bulk_mps() < 24) ? bulk_mps() : 24;
    for (int i = 0; i < 6; i++) begin
      if (spd() != 2'b00) begin send_sof_packet(frame); frame++; end
      usb_make_pattern(a, n - (i % 3), 8'h10 * i);
      queue_in(4'd1, a);
      poll_expect_data(4'd1, pid_of_toggle(ti), a, 1'b1, $sformatf("BULK_MIX IN %0d", i));
      ti = ~ti;
      usb_make_pattern(o, n - ((i + 1) % 3), 8'h90 + 8'(i));
      out_expect_ack(4'd2, pid_of_toggle(to), o, $sformatf("BULK_MIX OUT %0d", i));
      to = ~to;
      poll_expect_nak(4'd1, $sformatf("BULK_MIX IN idle %0d", i));
    end
  endtask
endclass

// ---- all fifteen endpoints (1..15), IN and OUT, independent toggles ---------------------------------------------------
class bulk_all_endpoints_sequence extends usb_bulk_base_sequence;
  `uvm_object_utils(bulk_all_endpoints_sequence)
  function new(string name = "bulk_all_endpoints_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned d[];
    for (int r = 0; r < 2; r++)                          // round 0: DATA0, round 1: DATA1
      for (int e = 1; e <= 15; e++) begin
        usb_make_pattern(d, 4 + (e % 5), 8'(16 * e + r));
        queue_in(4'(e), d);
        poll_expect_data(4'(e), pid_of_toggle(r[0]), d, 1'b1, $sformatf("BULK_ALL ep%0d IN round %0d", e, r));
        out_expect_ack(4'(e), pid_of_toggle(r[0]), d, $sformatf("BULK_ALL ep%0d OUT round %0d", e, r));
      end
    for (int e = 1; e <= 15; e++) poll_expect_nak(4'(e), $sformatf("BULK_ALL ep%0d idle", e));
  endtask
endclass
