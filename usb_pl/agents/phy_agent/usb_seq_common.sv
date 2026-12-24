// ============================================================================
// usb_seq_common.sv
//
// Common base class for the control and interrupt host sequences.
// Include order:
//   phy_tx / phy_rsp / phy_sqr
//   usb_packet_sequence_lib.sv      (usb_packet_sequence, usb_tgt_listener)
//   usb_seq_common.sv               (this file)
//   usb_control_sequence_lib.sv
//   usb_interrupt_sequence_lib.sv
//
// SIGNAL NAMES USED THROUGH p_sequencer.vif
//   The timing / reset helpers read or drive these names of phy_if. They are
//   the top-level port names of protocol_layer_top. If your phy_if names them
//   differently, change the five macros below. Nothing else in the library
//   touches them.
// ============================================================================
`ifndef USB_SEQ_COMMON_SV
`define USB_SEQ_COMMON_SV

`ifndef USB_VIF_RX_ACTIVE
  `define USB_VIF_RX_ACTIVE   p_sequencer.vif.rx_active
`endif
`ifndef USB_VIF_RX_SOP
  `define USB_VIF_RX_SOP      p_sequencer.vif.rx_sop
`endif
`ifndef USB_VIF_RX_EOP
  `define USB_VIF_RX_EOP      p_sequencer.vif.rx_eop
`endif
`ifndef USB_VIF_TX_VALID
  `define USB_VIF_TX_VALID    p_sequencer.vif.tx_byte_valid
`endif
`ifndef USB_VIF_TX_SOP
  `define USB_VIF_TX_SOP      p_sequencer.vif.tx_byte_sop
`endif
// Reset line. Used only by the two *_reset_mid_transfer tests. The line must
// be a variable that the test is allowed to write (see the README note).

// Kind of packet received from the DUT
typedef enum {RSP_NONE, RSP_ACK, RSP_NAK, RSP_STALL, RSP_NYET, RSP_DATA, RSP_OTHER} usb_rsp_kind_e;

// Interrupt endpoint maximum packet size per speed (shared by tests and sequences)
function automatic int unsigned usb_intr_mps_for_speed(bit [1:0] sp, int unsigned hs_mps);
  case (sp)
    2'b00:   return 8;
    2'b01:   return 64;
    default: return hs_mps;
  endcase
endfunction

// Deterministic payload: byte i = base + i * step
function automatic void usb_make_pattern(output byte unsigned a[],
                                         input int unsigned n,
                                         input byte unsigned base = 8'h00,
                                         input byte unsigned step = 8'h01);
  a = new[n];
  for (int unsigned i = 0; i < n; i++) a[i] = base + i * step;
endfunction

// ----------------------------------------------------------------------------
class usb_pl_seq_base extends usb_packet_sequence;
  `uvm_object_utils(usb_pl_seq_base)

  bit [6:0]    dev_addr          = 7'd0;
  bit [3:0]    ep_num            = 4'd0;

  // EP0 maximum packet size. Taken from the speed (LS 8, FS/HS 64) in
  // pre_start() unless mps_from_speed is cleared.
  int unsigned ep0_mps           = 64;
  bit          mps_from_speed    = 1'b1;
  int unsigned hs_intr_mps       = 1024;   // interrupt MPS used at high speed
  int unsigned mps_override      = 0;      // != 0: intr_mps() returns this value (bulk MPS variants)
  bit          allow_nyet        = 0;      // HS bulk OUT: out_expect_ack() also accepts NYET (data accepted, buffer nearly full)

  int unsigned max_nak_retries   = 3;
  // Clocks to wait for a complete DUT response packet.  0 = automatic: the host timeout (18 bit times LS/FS,
  // 816 HS) plus the time the longest packet takes on the wire at the byte rate of the speed mode.
  int unsigned response_timeout  = 0;
  // Clocks a sequence stays silent-checked after a packet the DUT must ignore.  0 = automatic
  // (a little more than the host timeout).
  int unsigned silence_clks      = 0;

  // Results and scoreboard data collected while running
  int unsigned nak_count;                  // NAK handshakes seen by the retry helpers
  byte unsigned in_data[$];                // payload bytes received from DUT DATA packets
  byte unsigned exp_out[$][];              // OUT packets the DUT ACKed (the endpoint must hold exactly these)

  // Response-time checking (RX doc 5.6): window in clocks after the host rx_eop
  bit          ta_check_en       = 1'b0;
  int unsigned ta_min_cyc;
  int unsigned ta_max_cyc;
  int unsigned ta_cycles;
  bit          ta_seen, ta_early, ta_active;
  bit          ta_in_pkt;   // between rx_sop and rx_eop of the host packet (rx_active tail excluded)

  function new(string name = "usb_pl_seq_base");
    super.new(name);
  endfunction

  // ---------------------------------------------------------------- set-up
  virtual task pre_start();
    super.pre_start();
    if (mps_from_speed) ep0_mps = (spd() == 2'b00) ? 8 : 64;
    // Response window in clocks from the host rx_eop to the first DUT byte, from USB 2.0 7.1.18
    // (LS/FS 2 .. 6.5 bit times, HS 8 .. 192) and the clock of the testbench (phy_if.clk_mhz, set by
    // CLK_MHZ in usb_pl_top.sv).  60 MHz: LS 80..260, FS 10..32, HS 1..24.
    // Keep in step with the *_TURNAROUND_* parameters of protocol_layer_top (the top derives them from the same clock).
    begin
      real cpb, minbt, maxbt;
      case (spd())
        2'b00:   begin cpb = (1000.0 / 1.5)   * clk_mhz / 1000.0; minbt = 2; maxbt = 6.5; end
        2'b01:   begin cpb = (1000.0 / 12.0)  * clk_mhz / 1000.0; minbt = 2; maxbt = 6.5; end
        default: begin cpb = (1000.0 / 480.0) * clk_mhz / 1000.0; minbt = 8; maxbt = 192; end
      endcase
      ta_min_cyc = ceil_clk(minbt, cpb);
      ta_max_cyc = floor_clk(maxbt, cpb);
    end
    // timing_init() (usb_packet_sequence) has already run in super.pre_start(): fill the automatic values
    begin
      int unsigned maxbytes = (spd() == 2'b10) ? 1024 + 3 : 64 + 3;
      // +TX_STALL_MAX=n makes every DUT byte take up to n clocks longer: the wait for a full packet grows with it
      if (response_timeout == 0)
        response_timeout = host_timeout_clks + maxbytes * (rx_byte_period + p_sequencer.vif.tx_stall_max) + 100;
      if (silence_clks     == 0) silence_clks     = host_timeout_clks + host_timeout_clks / 4 + 8;
    end
    prepare();
  endtask

  // Derived sequences fill setup_bytes / payloads here (speed is known).
  virtual function void prepare();
  endfunction

  function bit [1:0] spd();
    return p_sequencer.vif.speed;
  endfunction

  function int unsigned intr_mps();
    if (mps_override != 0) return mps_override;
    return usb_intr_mps_for_speed(spd(), hs_intr_mps);
  endfunction

  // ------------------------------------------------------- DUT responses
  protected task get_device_response(output phy_rsp rsp, output bit got);
    response_timeout_cycles = response_timeout;
    wait_device_response(rsp, got);
    if (got && ta_check_en) check_turnaround("response");
  endtask

  protected task expect_handshake(input bit [7:0] expected_pid, input string context_name);
    phy_rsp rsp; bit got;
    get_device_response(rsp, got);
    if (!got) return;
    if (rsp.bytes.size() != 1 || rsp.get_pid() != expected_pid)
      `uvm_error("HS", $sformatf("%s: expected handshake %02h, got %02h (%0d bytes)",
                                 context_name, expected_pid, rsp.get_pid(), rsp.bytes.size()))
  endtask

  // No response at all is the expected outcome.
  protected task expect_silence(input string context_name, input int unsigned window = 0);
    phy_rsp rsp; bit got;
    response_timeout_cycles = (window != 0) ? window : silence_clks;
    wait_optional_response(rsp, got);
    if (got)
      `uvm_error("SILENCE", $sformatf("%s: DUT answered PID=%02h (%0d bytes) but must stay silent",
                                       context_name, rsp.get_pid(), rsp.bytes.size()))
    else
      `uvm_info("SILENCE", $sformatf("%s: no response (expected)", context_name), UVM_LOW)
  endtask

  protected function usb_rsp_kind_e classify(phy_rsp r);
    if (r == null || r.bytes.size() == 0) return RSP_NONE;
    if (r.bytes.size() == 1) begin
      case (r.get_pid())
        PID_ACK:   return RSP_ACK;
        PID_NAK:   return RSP_NAK;
        PID_STALL: return RSP_STALL;
        PID_NYET:  return RSP_NYET;
        default:   return RSP_OTHER;
      endcase
    end
    if (is_data_pid(r.get_pid())) return RSP_DATA;
    return RSP_OTHER;
  endfunction

  protected function void get_payload(phy_rsp r, output byte unsigned p[]);
    int n;
    n = (r == null) ? 0 : (r.bytes.size() - 3);
    if (n < 0) n = 0;
    p = new[n];
    for (int i = 0; i < n; i++) p[i] = r.bytes[i + 1];
  endfunction

  protected function bit bytes_equal(byte unsigned a[], byte unsigned b[]);
    if (a.size() != b.size()) return 0;
    foreach (a[i]) if (a[i] != b[i]) return 0;
    return 1;
  endfunction

  // CRC16 check written straight from USB 2.0 8.3.5, independent of calc_crc16():
  // seed FFFF, polynomial 8005 (shift left), data bits LSB first, wire byte order.
  // A good packet (payload + both CRC bytes) leaves the residual 800D.
  protected function bit spec_crc16_residual_ok(phy_rsp r);
    bit [15:0] rem;
    bit fb;
    if (r == null || r.bytes.size() < 3) return 0;
    rem = 16'hFFFF;
    for (int i = 1; i < r.bytes.size(); i++)
      for (int b = 0; b < 8; b++) begin
        fb  = rem[15] ^ r.bytes[i][b];
        rem = {rem[14:0], 1'b0};
        if (fb) rem = rem ^ 16'h8005;
      end
    return (rem == 16'h800D);
  endfunction

  // ---------------------------------------------- generic host transactions
  // IN transaction on any endpoint.
  //   must_respond = 1 : a missing response is an error.
  //   ack_data     = 1 : a good DATA packet is ACKed.
  protected task host_in(input  bit [3:0]      ep,
                         input  bit            ack_data,
                         input  bit            must_respond,
                         output phy_rsp        rsp,
                         output usb_rsp_kind_e kind);
    bit got;
    send_token_packet(PID_IN, dev_addr, ep);
    if (must_respond) get_device_response(rsp, got);
    else begin
      response_timeout_cycles = response_timeout;
      wait_optional_response(rsp, got);
    end
    kind = got ? classify(rsp) : RSP_NONE;
    if (kind == RSP_DATA) begin
      if (!check_response_crc16(rsp) || !spec_crc16_residual_ok(rsp)) begin
        `uvm_error("HOST_IN", "DUT DATA packet has a bad CRC16; host ACK suppressed")
        kind = RSP_OTHER;
        return;
      end
      if (ack_data) send_handshake_packet(PID_ACK);
    end
    else if (kind == RSP_NAK) nak_count++;
  endtask

  // OUT transaction on any endpoint.
  protected task host_out(input  bit [3:0]      ep,
                          input  bit [7:0]      data_pid,
                          input  byte unsigned  payload[],
                          input  bit            must_respond,
                          output phy_rsp        rsp,
                          output usb_rsp_kind_e kind);
    bit got;
    send_token_packet(PID_OUT, dev_addr, ep);
    send_data_packet(data_pid, payload);
    if (must_respond) get_device_response(rsp, got);
    else begin
      response_timeout_cycles = response_timeout;
      wait_optional_response(rsp, got);
    end
    kind = got ? classify(rsp) : RSP_NONE;
    if (kind == RSP_NAK) nak_count++;
  endtask

  // Compare a received DATA packet with the expected PID and payload.
  protected function void check_data_rsp(input string tag, phy_rsp rsp, usb_rsp_kind_e kind,
                                         bit [7:0] exp_pid, byte unsigned exp_payload[]);
    byte unsigned got_p[];
    if (kind != RSP_DATA) begin
      `uvm_error(tag, $sformatf("expected DATA PID %02h, got kind=%s", exp_pid, kind.name()))
      return;
    end
    if (rsp.get_pid() != exp_pid)
      `uvm_error(tag, $sformatf("data PID %02h, expected %02h", rsp.get_pid(), exp_pid))
    get_payload(rsp, got_p);
    if (!bytes_equal(got_p, exp_payload))
      `uvm_error(tag, $sformatf("payload mismatch: got %0d bytes, expected %0d bytes", got_p.size(), exp_payload.size()))
  endfunction

  // ------------------------------------------- host timeout edge helpers
  // The device waits 16 .. 18 bit times (LS/FS) or 736 .. 816 bit times (HS) for the packet it expects (8.7.2).
  // A packet that arrives within the lower limit must be accepted; one that arrives after the upper limit must be ignored.
  // The edge tests stay edge_margin clocks away from each limit (the clock count of the sequence is not exact).
  protected function int unsigned edge_clks(input bit in_time);
    if (in_time) return (to_ok_clks > edge_margin) ? to_ok_clks - edge_margin : 1;
    return host_timeout_clks + edge_margin;
  endfunction

  // Idle so that the next host packet starts about 'gap' clocks after the end of the DUT packet 'rsp'.
  protected task idle_after_dut(input phy_rsp rsp, input int unsigned gap);
    real elapsed; int unsigned e, n;
    elapsed = ($realtime / 1ns - rsp.end_ns) * clk_mhz / 1000.0;
    e = int'(elapsed);
    n = (gap > e + 1) ? gap - e - 1 : 0;
    after_dut = 0;                              // this replaces the usual host_resp_idle
    send_idle(n);
  endtask

  // IN transaction (data must come back), then the host ACK at the edge of the device timeout.
  protected task edge_in_ack(input bit [3:0] ep, input bit in_time, output phy_rsp rsp, output usb_rsp_kind_e kind);
    host_in(ep, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_DATA) return;
    idle_after_dut(rsp, edge_clks(in_time));
    // The DUT pulses its PID-decoded output for an ACK that comes after its timeout too (it only ignores it
    // for its own toggle). Tell the endpoint model, otherwise it retires the IN packet and the repeated IN
    // returns the next packet's bytes (SB_RETRY).
    if (!in_time && tgt != null) tgt.host_late_ack();
    send_handshake_packet(PID_ACK);
  endtask

  // OUT token, then the DATA packet at the edge of the device timeout (token end to DATA start).
  protected task edge_out_data(input bit [3:0] ep, input bit [7:0] pid, input byte unsigned payload[], input bit in_time);
    int unsigned base, want;
    send_token_packet(PID_OUT, dev_addr, ep);
    base = rx_active_tail_cycles + inter_packet_idle + 1;      // gap already spent: tail + idle after the token + the sop clock
    want = edge_clks(in_time);
    send_idle((want > base) ? want - base : 0);
    send_data_packet(pid, payload);
  endtask

  // PHY back-pressure for the DUT TX path: tx_byte_ready stays low for up to 'extra' additional clocks after every
  // accepted byte (random, per byte).  0 = no extra stall.  The previous value is restored by stall_restore().
  int unsigned stall_saved;
  protected function void stall_set(input int unsigned extra);
    stall_saved = p_sequencer.vif.tx_stall_max;
    p_sequencer.vif.tx_stall_max = extra;
    // a stalled packet takes longer on the wire: the response timeout grows with the packet length
    response_timeout = host_timeout_clks + ((spd() == 2'b10) ? 1027 : 67) * (rx_byte_period + extra) + 100;
  endfunction
  protected function void stall_restore();
    p_sequencer.vif.tx_stall_max = stall_saved;
    response_timeout = host_timeout_clks + ((spd() == 2'b10) ? 1027 : 67) * (rx_byte_period + stall_saved) + 100;
  endfunction

  // ------------------------------------------------- response-time watcher
  // Start with:  fork : ta_blk  turnaround_watcher();  join_none
  // Stop with :  disable ta_blk;
  protected task turnaround_watcher();
    ta_seen = 0; ta_early = 0; ta_active = 0; ta_cycles = 0; ta_in_pkt = 0;
    forever begin
      @(posedge p_sequencer.vif.clk);
      if (`USB_VIF_RX_SOP) begin
        ta_active = 0; ta_seen = 0; ta_in_pkt = 1;
      end
      if (`USB_VIF_TX_VALID && `USB_VIF_TX_SOP) begin
        if (ta_active) begin ta_seen = 1; ta_active = 0; end
        else if (ta_in_pkt && !`USB_VIF_RX_EOP) ta_early = 1;   // DUT answered before the host packet ended (the rx_active tail after rx_eop is not 'early')
      end
      else if (ta_active) ta_cycles++;
      if (`USB_VIF_RX_EOP && `USB_VIF_RX_ACTIVE) begin
        ta_active = 1; ta_cycles = 0; ta_seen = 0; ta_in_pkt = 0;
      end
    end
  endtask

  protected function void check_turnaround(input string tag);
    if (ta_early)
      `uvm_error("TURNAROUND", $sformatf("%s: DUT started its response before the host packet ended (rx_eop)", tag))
    if (!ta_seen)
      `uvm_warning("TURNAROUND", $sformatf("%s: tx_byte_sop was not observed by the watcher", tag))
    else if (ta_cycles < ta_min_cyc || ta_cycles > ta_max_cyc)
      `uvm_error("TURNAROUND", $sformatf("%s: response started %0d clk after rx_eop, window is %0d..%0d",
                                         tag, ta_cycles, ta_min_cyc, ta_max_cyc))
    else
      `uvm_info("TURNAROUND", $sformatf("%s: response started %0d clk after rx_eop (window %0d..%0d)",
                                        tag, ta_cycles, ta_min_cyc, ta_max_cyc), UVM_LOW)
    ta_early = 0;
  endfunction

  // ------------------------------------------------------------- reset
  // Pulses rst_n low through the test bridge (tgt.host_rst), because rst_n is a net.
  protected task pulse_reset(input int unsigned cycles = 4);
    if (tgt == null) begin
      `uvm_error("RESET", "tgt bridge not set: cannot pulse rst_n")
      return;
    end
    tgt.host_rst(1'b0);
    repeat (cycles) @(posedge p_sequencer.vif.clk);
    tgt.host_rst(1'b1);
    repeat (4) @(posedge p_sequencer.vif.clk);
  endtask

endclass

`endif
