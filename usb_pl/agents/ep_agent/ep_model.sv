`ifndef EP_MODEL_SV
`define EP_MODEL_SV

// ============================================================================
// ep_model : USB 2.0 device-side endpoint logic ("endpoint top") around
//            protocol_layer_top. Reactive, no sequencer. Supports CONTROL,
//            BULK, INTERRUPT and ISOCHRONOUS endpoint contexts. ISO uses
//            no ACK handshake and no DATA toggle; BULK/INT use ACK/NAK/STALL
//            and DATA0/DATA1 toggling; CONTROL follows EP0 stage rules.
//
//  Ports of the RTL top it uses
//    drives  : transaction_type, endpoint_stalled, payload_in/_valid/_last,
//              endpoint_space_available, endpoint_data_available,
//              transaction_per_frame, endpoint_nyet, send_zlp,
//              endpoint_underrun, device_address, device_addr_valid,
//              endpoint_toggle_clr[15:0], endpoint_enable[15:0]
//    samples : payload_request, payload_ready, endpoint_address,
//              in_transaction_ack_valid, payload_out/_valid/_last,
//              setup_data/_valid/_last, speed
//    (removed from the RTL top: ep_q_ok, pid_out, pid_valid.
//     device_address is now an INPUT of the DUT.)
//    probes  : rx_pkt_valid, rx_pid  (DUT internal, tied in tb_top)
//
//  The top has no ep_accept port: the accept / drop decision of "block 10" is
//  taken inside this model in the cycle of rx_pkt_valid (halt, toggle, room).
// ============================================================================
// One OUT DATA packet on its way from the DUT to the endpoint: its PID has been released, its payload may
// still be streaming on payload_out while the host already sends the next token or packet.
class ep_rx_ctx;
  ep_pkt       pkt;
  bit          accept, toggle_ok, decided;
  bit          setup_data, corrupt, addr_ok, valid, cur_setup;
  bit          drain;           // the application consumes this packet as soon as it is complete
  int unsigned wait_cnt;
endclass

class ep_model extends uvm_component;
  `uvm_component_utils(ep_model)

  virtual ep_if vif;

  uvm_analysis_port #(ep_pkt) ap_out;     // accepted OUT data packet
  uvm_analysis_port #(ep_pkt) ap_setup;   // 8-byte SETUP packet
  uvm_analysis_port #(ep_pkt) ap_in;      // IN packet acknowledged by the host

  ep_ctx out_ep[16];
  ep_ctx in_ep [16];

  // ---------------- behaviour knobs (public) -------------------------------
  int unsigned in_req_delay_min  = 0;     // clocks from payload_request to first byte
  int unsigned in_req_delay_max  = 0;     //   (make it large to provoke bt_timeout)
  int unsigned in_byte_gap_min   = 0;
  int unsigned in_byte_gap_max   = 0;
  int unsigned nospace_pct       = 0;     // % of tokens answered "no space"
  int          force_space       = -1;    // -1 auto, 0 low, 1 high
  int          force_data        = -1;
  int          force_nyet        = -1;
  int          force_accept      = -1;    // forces the internal accept of OUT data (not SETUP)
  bit          auto_drain        = 0;     // application consumes OUT data immediately
  bit          flush_in_on_setup = 1;
  bit          check_toggle      = 1;     // 0 when only the DUT checks toggle
  bit          check_addr        = 1;     // ignore tokens whose rx_addr != func_addr (8.3.2)
  bit [6:0]    func_addr         = 7'd0;  // function address set by SET_ADDRESS
  bit [1:0]    trans_per_frame   = 2'b00; // driven on transaction_per_frame
  bit          dev_addr_valid    = 1;     // driven on device_addr_valid (address 0 = default state is valid)
  int          force_underrun    = -1;    // -1 -> 0, 1 forces endpoint_underrun high
  bit          use_query_probe   = 0;     // optional early token probe; default uses set_target() from host BFM

  // ---- knobs added for the control / interrupt sequence tests --------------
  int unsigned rx_pay_wait_max   = 32;    // clocks to wait for the first payload byte before calling an OUT packet zero-length
  bit          auto_ctrl_zlp     = 1;     // control IN: append a ZLP when the data sent is a multiple of MPS and < wLength
  int unsigned nak_in_tokens     = 0;     // NAK the first N IN tokens addressed to nak_ep
  int unsigned nak_out_tokens    = 0;     // NAK the first N OUT tokens addressed to nak_ep
  int unsigned nak_ep            = 0;     // endpoint the NAK counters apply to
  bit          stall_ep0_after_setup = 0; // one shot: halt EP0 right after the next SETUP has been processed

  // ---------------- statistics ---------------------------------------------
  int unsigned n_out_ok, n_out_dup, n_out_drop, n_setup, n_in_ack, n_in_resend, n_unexp;

  // ---------------- internal state -----------------------------------------
  protected event        state_chg;
  protected bit [3:0]    tgt_ep;
  protected bit [3:0]    tgt_pid = PID_OUT;
  protected bit [6:0]    tgt_addr;
  protected bit [15:0]   tclr_req;      // pending endpoint_toggle_clr pulse mask
  protected bit          tgt_addr_valid;
  protected int unsigned in_tok_cnt, out_tok_cnt;
  protected bit [7:0]    preload_q[$];
  protected bit          preload_valid;
  protected bit [3:0]    cur_pid;         // last released token
  protected bit [3:0]    cur_ep;
  protected bit          cur_valid, cur_setup, cur_addr_ok = 1;
  protected bit          nospace_roll;
  protected bit          in_wait_ack, in_serving, in_resent;
  protected bit [3:0]    in_pkt_pid;
  protected bit [3:0]    in_sent_ep;
  // EP0 control-transfer bookkeeping (OUT data stage and deferred SET_ADDRESS).
  protected int unsigned ctrl_out_expected, ctrl_out_received;
  protected bit          ctrl_out_data_pending;
  protected bit          pending_address_valid;
  protected bit [6:0]    pending_address;
  protected bit [7:0]    configuration_value;

  protected ep_rx_ctx    rx_wait;       // packet released by the DUT, first payload byte not seen yet
  protected ep_rx_ctx    rx_pend[$];    // released packets whose payload is queued behind the packet that is still streaming (HS: the DUT streams
                                        // 512 bytes while the host already sent the next packets)
  protected ep_rx_ctx    rx_cur;        // packet whose payload is streaming now (may overlap the next token / packet)
  protected bit          rx_byte_taken; // a payload byte was collected in this clock
  protected bit          rx_valid_q;
  protected bit [3:0]    rx_pid_q;
  bit                    ignore_next_ack;     // set by the host BFM: the next ACK is deliberately late, keep the IN packet
  bit                    corrupt_next_data;   // set by the host BFM: the next DATA packet is corrupted on purpose
  protected ep_pkt       set_pkt;

  // SETUP sampling protection. A byte may be accepted only once per clock
  // timestamp, and only while a SETUP DATA packet is active.
  protected time         last_setup_sample_time;
  protected bit          setup_sample_time_valid;
  protected bit          setup_complete;
  protected bit          setup_discard;

  function new(string name = "ep_model", uvm_component parent);
    super.new(name, parent);
  endfunction

  function void build_phase(uvm_phase phase);
    super.build_phase(phase);
    if (!uvm_config_db#(virtual ep_if)::get(this, "", "vif", vif))
      `uvm_fatal("EP_MODEL", "virtual ep_if not set (key \"vif\")")
    ap_out   = new("ap_out",   this);
    ap_setup = new("ap_setup", this);
    ap_in    = new("ap_in",    this);
    if (nospace_pct > 100) `uvm_fatal("EP_MODEL", "nospace_pct must be 0..100")
    foreach (out_ep[i]) out_ep[i] = ep_ctx::type_id::create($sformatf("out_ep%0d", i));
    foreach (in_ep[i])  in_ep[i]  = ep_ctx::type_id::create($sformatf("in_ep%0d",  i));
    // EP0 exists after bus reset. Speed may still be X during build_phase,
    // so establish its context here and validate explicit configurations later.
    out_ep[0].init = 1; out_ep[0].typ = EP_CTRL; out_ep[0].mps = 64;
    in_ep [0].init = 1; in_ep [0].typ = EP_CTRL; in_ep [0].mps = 64;
  endfunction

  // ==========================================================================
  //  Control API
  // ==========================================================================
  // Configure one endpoint direction. Configure IN and OUT directions
  // separately for non-control endpoints. Legal MPS is checked against speed
  // and transfer type (USB2 LS/FS/HS). EP0 CONTROL configures both directions.
  function void configure_ep(int unsigned ep, bit is_in, ep_type_e typ,
                             int unsigned mps, int unsigned depth = 1024);
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", $sformatf("bad endpoint %0d", ep))
    if (ep == 0 && typ != EP_CTRL)
      `uvm_fatal("EP_MODEL", "endpoint zero must be CONTROL")
    if (!(vif.speed inside {2'b00, 2'b01, 2'b10}))
      `uvm_fatal("EP_MODEL", $sformatf("USB2.0 speed must be stable before configure_ep; speed=%b", vif.speed))
    if (!legal_mps(ep, typ, mps))
      `uvm_fatal("EP_MODEL", $sformatf("illegal USB2.0 MPS: speed=%0b ep=%0d type=%0d mps=%0d",
                                        vif.speed, ep, typ, mps))
    if (depth < mps)
      `uvm_fatal("EP_MODEL", $sformatf("endpoint buffer depth %0d is smaller than MPS %0d", depth, mps))
    c = is_in ? in_ep[ep] : out_ep[ep];
    c.init = 1; c.typ = typ; c.mps = mps; c.depth = depth;
    // USB DATA toggle initialization:
    //   CONTROL: DATA1 after SETUP (EP0 runtime is reset by on_setup_done).
    //   BULK/INT: DATA0 after bus reset or endpoint configuration.
    //   ISO: no DATA toggle/handshake sequencing is used.
    c.toggle = (typ == EP_CTRL) ? 1'b1 : 1'b0;
    if (typ == EP_CTRL) begin
      out_ep[ep].init = 1; out_ep[ep].typ = EP_CTRL; out_ep[ep].mps = mps;
      in_ep [ep].init = 1; in_ep [ep].typ = EP_CTRL; in_ep [ep].mps = mps;
      out_ep[ep].depth = depth; in_ep[ep].depth = depth;
    end
    ->state_chg;
  endfunction

  function void configure_hs_periodic(int unsigned ep, bit is_in,
                                      ep_type_e typ, int unsigned mps,
                                      int unsigned transactions,
                                      int unsigned depth = 4096);
    if (vif.speed != 2'b10 || !(typ inside {EP_ISO, EP_INT}))
      `uvm_fatal("EP_MODEL", "high-bandwidth periodic configuration requires HS ISO/INT endpoint")
    if (!(transactions inside {[1:3]}))
      `uvm_fatal("EP_MODEL", "HS periodic transactions per microframe must be 1..3")
    configure_ep(ep, is_in, typ, mps, depth);
    if (is_in) in_ep[ep].hs_transactions = transactions;
    else       out_ep[ep].hs_transactions = transactions;
  endfunction

  // Tell the model which token the host is about to send (static query mode)
  function void set_target(int unsigned ep, usb_pid_e pid);
    if (ep > 15) `uvm_fatal("EP_MODEL", "set_target endpoint out of range")
    if (!is_token(pid)) `uvm_fatal("EP_MODEL", "set_target requires OUT/IN/SETUP/PING token PID")
    tgt_ep = ep; tgt_pid = pid;
    ->state_chg;
  endfunction

  // Same as set_target() plus the address carried in the host token. The model drives
  // device_address / device_addr_valid into the DUT, which filters foreign tokens itself;
  // the address is also kept here so the model-side bookkeeping ignores them.
  // Every IN / OUT token for nak_ep is counted for the nak_*_tokens knobs.
  function void set_target_full(int unsigned ep, usb_pid_e pid, bit [6:0] addr);
    set_target(ep, pid);
    tgt_addr = addr; tgt_addr_valid = 1;
    ignore_next_ack   = 0;
    corrupt_next_data = 0;                      // a new token: the previous corrupted packet is over
    if (ep == nak_ep && addr == func_addr) begin
      if (pid == PID_IN)  in_tok_cnt++;
      if (pid == PID_OUT) out_tok_cnt++;
    end
    ->state_chg;
  endfunction

  // Set the NAK knobs and restart the token counters.
  function void set_nak_tokens(int unsigned ep, int unsigned n_in, int unsigned n_out);
    nak_ep = ep; nak_in_tokens = n_in; nak_out_tokens = n_out;
    in_tok_cnt = 0; out_tok_cnt = 0;
    ->state_chg;
  endfunction

  // Data returned by the next device-to-host control SETUP (any bRequest), cut to wLength.
  // An empty queue gives a zero-length data stage packet.
  function void preload_control_in(bit [7:0] d[$]);
    preload_q = d; preload_valid = 1;
  endfunction

  protected function bit in_nak_active();
    return (nak_in_tokens != 0) && (tgt_ep == nak_ep) && (in_tok_cnt <= nak_in_tokens);
  endfunction
  protected function bit out_nak_active();
    return (nak_out_tokens != 0) && (tgt_ep == nak_ep) && (out_tok_cnt <= nak_out_tokens);
  endfunction

  // Pulse endpoint_toggle_clr[ep] for one clock (also usable directly from a test).
  function void pulse_toggle_clr(int unsigned ep);
    if (ep > 15) `uvm_fatal("EP_MODEL", "pulse_toggle_clr endpoint out of range")
    tclr_req[ep] = 1'b1;
  endfunction

  function void set_func_addr(bit [6:0] a);
    func_addr = a; ->state_chg;
  endfunction

  function void set_halt(int unsigned ep, bit is_in, bit halt);
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", "set_halt endpoint out of range")
    c = is_in ? in_ep[ep] : out_ep[ep];
    c.halted = halt;
    if (!halt) begin
      c.toggle = 0;                           // ClearFeature(ENDPOINT_HALT) resets toggle (9.4.5)
      tclr_req[ep] = 1'b1;                    // one-clock pulse on endpoint_toggle_clr[ep]
    end
    if (c.typ == EP_CTRL) begin
      out_ep[ep].halted = halt; in_ep[ep].halted = halt;
      if (!halt) begin out_ep[ep].toggle = 0; in_ep[ep].toggle = 0; end
    end
    ->state_chg;
  endfunction

  function void queue_in_data(int unsigned ep, bit [7:0] data[$]);
    ep_pkt p = ep_pkt::type_id::create("in_pkt");
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", "queue_in_data endpoint out of range")
    c = in_ep[ep];
    if (!c.init) `uvm_fatal("EP_MODEL", $sformatf("IN ep%0d not configured", ep))
    if (c.halted) `uvm_fatal("EP_MODEL", $sformatf("cannot queue IN data to halted ep%0d", ep))
    if (data.size() > c.mps)
      `uvm_fatal("EP_MODEL", $sformatf("IN packet %0d bytes > mps %0d", data.size(), c.mps))
    p.ep = ep; p.is_in = 1; p.data = data;
    c.q.push_back(p);
    ->state_chg;
  endfunction

  // Convenience API for BULK/INT/CTRL IN stream tests: split a byte stream
  // into endpoint-MPS packets. Non-ISO packets remain queued until ACK.
  // For ISO, each queued packet is retired after its transmission without ACK.
  function void queue_in_stream_data(int unsigned ep, bit [7:0] data[$]);
    bit [7:0] chunk[$];
    int unsigned offset, n, j;
    if (ep > 15 || !in_ep[ep].init)
      `uvm_fatal("EP_MODEL", $sformatf("IN ep%0d is not configured", ep))
    offset = 0;
    if (data.size() == 0) begin
      queue_in_zlp(ep);
      return;
    end
    while (offset < data.size()) begin
      chunk.delete();
      n = data.size() - offset;
      if (n > in_ep[ep].mps) n = in_ep[ep].mps;
      for (j = 0; j < n; j++) chunk.push_back(data[offset+j]);
      queue_in_data(ep, chunk);
      offset += n;
    end
  endfunction

  // Queue one packet for an IN endpoint without splitting it. This is useful
  // for isochronous traffic where each call represents one service-interval
  // transaction. ISO packets are retired after transmission; no host ACK is
  // expected. For BULK/INT/CTRL, the packet remains queued until host ACK.
  function void queue_in_packet(int unsigned ep, bit [7:0] data[$]);
    queue_in_data(ep, data);
  endfunction

  function void queue_in_zlp(int unsigned ep);
    bit [7:0] e[$];
    queue_in_data(ep, e);
  endfunction

  function bit pop_out_pkt(int unsigned ep, output ep_pkt p);
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", "pop_out_pkt endpoint out of range")
    c = out_ep[ep];
    if (c.q.size() == 0) return 0;
    p = c.q.pop_front();
    c.used -= p.data.size();
    ->state_chg;
    return 1;
  endfunction

  // The application empties the OUT buffer of one endpoint: packets already received are consumed now,
  // a packet that is still streaming is consumed as soon as it is complete.
  function void drain_out_ep(int unsigned ep);
    ep_pkt p;
    while (pop_out_pkt(ep, p)) begin end
    if (rx_cur  != null && rx_cur.pkt.ep  == ep) rx_cur.drain  = 1;
    if (rx_wait != null && rx_wait.pkt.ep == ep) rx_wait.drain = 1;
    foreach (rx_pend[i]) if (rx_pend[i].pkt.ep == ep) rx_pend[i].drain = 1;
  endfunction

  function int unsigned out_pkts_pending(int unsigned ep);
    if (ep > 15) `uvm_fatal("EP_MODEL", "out_pkts_pending endpoint out of range")
    return out_ep[ep].q.size();
  endfunction

  function void flush_ep(int unsigned ep, bit is_in);
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", "flush_ep endpoint out of range")
    c = is_in ? in_ep[ep] : out_ep[ep];
    c.q.delete(); c.used = 0;
    ->state_chg;
  endfunction

  // ==========================================================================
  //  Helpers
  // ==========================================================================
  protected function bit is_hs();  return (vif.speed == 2'b10); endfunction
  protected function bit is_token(bit [3:0] p);
    return (p == PID_OUT) || (p == PID_IN) || (p == PID_SETUP) || (p == PID_PING);
  endfunction
  protected function bit is_data(bit [3:0] p);
    return (p == PID_DATA0) || (p == PID_DATA1) || (p == PID_DATA2) || (p == PID_MDATA);
  endfunction

  // USB 2.0 DATA2/MDATA are reserved for high-speed high-bandwidth
  // isochronous operation; they are not generic toggle PIDs.
  protected function bit data_pid_legal(ep_ctx c, bit [3:0] pid);
    if (pid == PID_DATA0 || pid == PID_DATA1) return 1;
    if (c.typ != EP_ISO || !is_hs()) return 0;
    if (pid == PID_DATA2) return (c.hs_transactions >= 3);
    if (pid == PID_MDATA) return (c.hs_transactions >= 2);
    return 0;
  endfunction

  protected function bit legal_mps(int unsigned ep, ep_type_e typ, int unsigned mps);
    case (vif.speed)
      2'b00: begin // Low Speed
        if (typ == EP_CTRL) return (ep == 0 && mps == 8);
        if (typ == EP_INT)  return (ep != 0 && mps inside {[1:8]});
        return 0;
      end
      2'b01: begin // Full Speed
        case (typ)
          EP_CTRL: return (ep == 0) ? (mps inside {8,16,32,64}) : (mps inside {8,16,32,64});
          EP_BULK: return (mps inside {8,16,32,64});
          EP_INT:  return (mps inside {[1:64]});
          EP_ISO:  return (mps inside {[1:1023]});
        endcase
      end
      2'b10: begin // High Speed
        case (typ)
          EP_CTRL: return (ep == 0 && mps == 64);
          EP_BULK: return (mps == 512);
          EP_INT:  return (mps inside {[1:1024]});
          EP_ISO:  return (mps inside {[1:1024]});
        endcase
      end
      default: return 0; // USB 2.0 model excludes eUSB2V2 speed encoding 11
    endcase
    return 0;
  endfunction

  protected function int unsigned free_bytes(ep_ctx c);
    return (c.depth > c.used) ? (c.depth - c.used) : 0;
  endfunction
  protected function bit [1:0] tt_code(ep_type_e t);
    return t;                                    // transaction_type: CTRL=00, ISO=01, BULK=10, INT=11 (= ep_type_e)
  endfunction
  protected function int unsigned rnd(int unsigned lo, int unsigned hi);
    return (hi <= lo) ? lo : $urandom_range(hi, lo);
  endfunction
  protected task wait_clks(int unsigned n);
    repeat (n) @(posedge vif.clk);
  endtask

  // Endpoint and PID of the token currently being handled
  protected function void get_query(output bit [3:0] ep, output bit [3:0] pid);
    if (use_query_probe) begin
      ep  = vif.q_ep;
      pid = is_token(vif.q_pid) ? vif.q_pid : cur_pid;   // data PID phase: keep the token's direction
    end
    else begin
      ep = tgt_ep; pid = tgt_pid;
    end
  endfunction

  protected function bit toggle_matches(ep_ctx c, bit [3:0] pid);
    if (!data_pid_legal(c, pid)) return 0;
    if (c.typ == EP_ISO || !check_toggle) return 1;
    return (pid == PID_DATA0 && !c.toggle) || (pid == PID_DATA1 && c.toggle);
  endfunction

  protected function bit has_room(ep_ctx c);
    // Conservative endpoint admission: reserve one maximum-size packet.
    // A test may force backpressure, but never bypass endpoint legality.
    if (out_nak_active()) return 0;
    if (force_space >= 0) return force_space[0] && !nospace_roll;
    return (free_bytes(c) >= c.mps) && !nospace_roll;
  endfunction

  // Accept decision for the data packet released by rx_pkt_valid:
  //   not halted && PID matches toggle && room.  Toggle mismatch -> discard but DUT still ACKs (8.6.4).
  protected function bit calc_accept_for(int unsigned ep, bit [3:0] pid, bit setup, bit addr_ok, bit valid);
    ep_ctx c = out_ep[ep];
    if (!valid || !addr_ok) return 0;
    if (!c.init) return 0;
    if (setup) return (c.typ == EP_CTRL);       // SETUP is only for a control endpoint
    if (c.halted) return 0;
    if (!toggle_matches(c, pid)) return 0;
    if (force_accept >= 0) return force_accept[0]; // override buffer policy only
    if (!has_room(c))            return 0;
    return 1;
  endfunction

  // ==========================================================================
  //  Reset
  // ==========================================================================
  protected function void do_reset();
    foreach (out_ep[i]) out_ep[i].clear_runtime();
    foreach (in_ep[i])  in_ep[i].clear_runtime();
    // EP0 packet size is speed dependent: LS=8, FS/HS=64.
    if (vif.speed == 2'b00) begin out_ep[0].mps = 8; in_ep[0].mps = 8; end
    else if (vif.speed inside {2'b01,2'b10}) begin out_ep[0].mps = 64; in_ep[0].mps = 64; end
    in_tok_cnt = 0; out_tok_cnt = 0; preload_q.delete(); preload_valid = 0;
    cur_valid = 0; cur_setup = 0; cur_pid = 0; cur_ep = 0; cur_addr_ok = 1; nospace_roll = 0;
    in_wait_ack = 0; in_serving = 0; in_resent = 0; rx_wait = null; rx_cur = null; rx_pend.delete(); set_pkt = null;
    ctrl_out_expected = 0; ctrl_out_received = 0; ctrl_out_data_pending = 0;
    pending_address_valid = 0; pending_address = 0; configuration_value = 0;
    last_setup_sample_time = 0;
    setup_sample_time_valid = 0;
    setup_complete = 0;
    setup_discard = 0;
    vif.payload_in_valid <= 0; vif.payload_in_last <= '0; vif.payload_in <= '0;
    vif.endpoint_toggle_clr <= '0; tclr_req = '0;
    ->state_chg;
  endfunction

  task reset_watch();
    forever begin
      @(negedge vif.rst_n);
      do_reset();
    end
  endtask

  // ==========================================================================
  //  Combinational answers: transaction_type, status, enables
  // ==========================================================================
  task comb_driver();
    drive_comb();
    forever begin
      @(vif.q_ep or vif.q_pid or vif.rx_pkt_valid or vif.rx_pid or vif.endpoint_address
        or vif.speed or state_chg);
      drive_comb();
    end
  endtask

  protected function void drive_comb();
    bit [3:0] ep, eff_pid;
    bit       dir_in, nyet, space, avail;
    ep_ctx    co, ci, cs;

    get_query(ep, eff_pid);
    dir_in = (eff_pid == PID_IN);
    co = out_ep[ep]; ci = in_ep[ep];
    cs = dir_in ? ci : co;

    // ep_q_ok is gone from the RTL top; the DUT filters on device_address / device_addr_valid.
    vif.device_address       <= func_addr;
    vif.device_addr_valid <= dev_addr_valid;
    for (int i = 0; i < 16; i++)
      vif.endpoint_enable[i] <= out_ep[i].init || in_ep[i].init;
    vif.endpoint_underrun    <= (force_underrun > 0);
    vif.transaction_type <= tt_code(cs.typ);
    vif.transaction_per_frame <= trans_per_frame;
    vif.endpoint_stalled <= (eff_pid == PID_SETUP) ? 1'b0 : (cs.init && cs.halted);

    space = (force_space >= 0) ? force_space[0] : ((free_bytes(co) >= co.mps) && !nospace_roll);
    if (out_nak_active()) space = 0;
    vif.endpoint_space_available <= space;

    avail = (force_data >= 0) ? force_data[0]
          : (ci.init && ci.q.size() > 0 && ci.q[0].data.size() > 0);
    if (in_nak_active()) avail = 0;
    vif.endpoint_data_available <= avail;
    vif.send_zlp                <= ci.init && ci.q.size() > 0 && ci.q[0].data.size() == 0 && !in_nak_active();   // a NAKed IN token (busy status stage) gets no ZLP

    // NYET: HS bulk/control OUT only (8.5.1).  Length unknown when the handshake is chosen -> worst case.
    // NYET says "accepted, but no room for another packet", so it only goes with a packet that is accepted:
    // no space -> endpoint_space_available is low and the answer is NAK, endpoint_nyet stays low.
    nyet = is_hs() && !dir_in && (eff_pid == PID_OUT) && co.init && space &&
           (co.typ inside {EP_BULK, EP_CTRL}) && (free_bytes(co) < 2 * co.mps);
    if (eff_pid == PID_PING) begin
      // PING readiness is based on accepting one max-size OUT packet.
      nyet = is_hs() && co.init && (co.typ inside {EP_BULK, EP_CTRL}) &&
             (free_bytes(co) < co.mps);
    end
    if (force_nyet >= 0) nyet = force_nyet[0];
    vif.endpoint_nyet <= nyet;

  endfunction

  // ==========================================================================
  //  Receive path (sampled every clock)
  // ==========================================================================
  task rx_path();
    forever begin
      @(posedge vif.clk);
      vif.endpoint_toggle_clr <= tclr_req;   // 1-clock pulse, then cleared
      tclr_req = '0;
      if (!vif.rst_n) continue;

      rx_byte_taken = 0;
      if (rx_cur != null || rx_wait != null || rx_pend.size() > 0)
        rx_stream_step();

      // rx_pkt_valid can stay high for two clocks on packets without payload
      // (ACK, zero-length DATA). Handle each released packet once.
      if (vif.rx_pkt_valid && (!rx_valid_q || vif.rx_pid != rx_pid_q)) begin
        // previous packet had no payload: close it first. While an earlier packet is still streaming, the
        // payload of the waiting one cannot have started, so it stays waiting.
        if (rx_wait != null && rx_cur == null) close_waiting();
        on_pid(vif.rx_pid);
        // payload can be valid in the very clock the packet is released
        if (rx_wait != null && rx_cur == null && !rx_byte_taken && vif.payload_out_valid) start_stream();
      end
      rx_valid_q = vif.rx_pkt_valid;
      rx_pid_q   = vif.rx_pid;

      // setup_valid is a byte-valid handshake from the protocol layer.
      // Guard against duplicate calls at the same simulation timestamp and
      // ignore setup_* activity outside an active SETUP transaction.
      if (vif.setup_valid && cur_valid && cur_setup &&
          (cur_pid == PID_SETUP) && !setup_complete) begin
        if (!setup_sample_time_valid || ($time != last_setup_sample_time)) begin
          last_setup_sample_time = $time;
          setup_sample_time_valid = 1;
          `uvm_info("SETUP_DEBUG",
            $sformatf("TIME=%0t DATA=%02h VALID=%0b LAST=%0b COUNT=%0d",
                      $time, vif.setup_data, vif.setup_valid, vif.setup_last,
                      (set_pkt == null) ? 0 : set_pkt.data.size()),
            UVM_MEDIUM)
          on_setup_byte();
        end
      end
    end
  endtask

  protected function void on_pid(bit [3:0] pid);
    bit was_wait = in_wait_ack;
    if (pid != PID_IN) in_wait_ack = 0;           // anything but ACK/IN ends the ACK wait (8.6.4)

    if (is_token(pid)) begin
      //cur_pid = pid; cur_ep = vif.endpoint_address; cur_valid = 1;
      cur_pid = pid; cur_ep = use_query_probe ? vif.endpoint_address : tgt_ep; cur_valid = 1;
      cur_setup   = (pid == PID_SETUP);
      cur_addr_ok = !check_addr || !tgt_addr_valid || (tgt_addr == func_addr);
      if (pid == PID_SETUP) begin
        // A new SETUP token starts a fresh 8-byte DATA0 collection.
        set_pkt = null;
        setup_complete = 0;
        setup_discard = 0;
        setup_sample_time_valid = 0;
      end
      nospace_roll = (nospace_pct != 0) && ($urandom_range(99, 0) < nospace_pct);
      if (!cur_addr_ok)
        `uvm_info("EP_MODEL", $sformatf("token for address %0d (function %0d) ignored",
                                        tgt_addr, func_addr), UVM_HIGH)
      if (pid == PID_SETUP && cur_addr_ok &&
          (cur_ep != 0 || !out_ep[cur_ep].init || out_ep[cur_ep].typ != EP_CTRL))
        `uvm_error("EP_MODEL", $sformatf("SETUP must target control endpoint zero, got ep%0d", cur_ep))
	if (pid == PID_IN && cur_addr_ok && !in_serving) begin
	ep_ctx c = in_ep[cur_ep];
        // An IN token on EP0 during a control-OUT data stage is the status stage: the host
        // never sends IN while it still has OUT data to deliver. Queue the status ZLP here
        // so it does not depend on counting the OUT bytes (payload_out_valid).
        if (cur_ep == 0 && ctrl_out_data_pending && c.q.size() == 0) begin
          ctrl_out_data_pending = 0;
          queue_in_zlp(0);
          `uvm_info("EP_MODEL", "IN token during control OUT data stage: status ZLP queued", UVM_MEDIUM)
        end
        // zero-length head packet: DUT sends the ZLP itself (send_zlp), host ACK retires it
        if (c.init && !c.halted && c.q.size() > 0 && c.q[0].data.size() == 0) begin
          in_pkt_pid = (c.typ == EP_ISO) ? PID_DATA0 :
                       (c.toggle ? PID_DATA1 : PID_DATA0);
          in_wait_ack = (c.typ != EP_ISO);
        end
      end
    end
    else if (is_data(pid)) begin
      if (cur_valid && (cur_pid == PID_OUT || cur_pid == PID_SETUP)) begin
        ep_rx_ctx x;
        if (rx_wait != null) begin
          if (rx_cur == null) close_waiting();     // no payload came: zero-length
          else begin rx_pend.push_back(rx_wait); rx_wait = null; end   // its payload is queued behind the streaming packet
        end
        x = new();
        x.pkt = ep_pkt::type_id::create("out_pkt");
        x.pkt.ep = cur_ep; x.pkt.pid = pid; x.pkt.is_in = 0; x.pkt.is_setup = cur_setup; x.pkt.t = $time;
        x.setup_data = cur_setup; x.cur_setup = cur_setup;
        x.corrupt    = corrupt_next_data; corrupt_next_data = 0;
        x.addr_ok    = cur_addr_ok; x.valid = cur_valid;
        if (rx_cur == null && rx_pend.size() == 0) begin
          decide_rx(x);                            // else when it becomes the head (toggle / room change then)
          rx_wait = x;
        end
        else rx_pend.push_back(x);
      end
      else begin
        `uvm_warning("EP_MODEL", $sformatf("data PID %04b without OUT/SETUP token", pid)) n_unexp++;
      end
    end
    else if (pid == PID_ACK) begin
      if (cur_valid && cur_pid == PID_IN && was_wait && cur_addr_ok &&
        in_ep[cur_ep].typ != EP_ISO) begin
        if (ignore_next_ack) begin
          ignore_next_ack = 0;
          `uvm_info("EP_MODEL", "late host ACK ignored by the model: the IN packet stays queued", UVM_MEDIUM)
        end
        else on_in_ack();
      end
      else begin
        if (cur_valid && cur_pid == PID_IN && in_ep[cur_ep].typ == EP_ISO)
          `uvm_warning("EP_MODEL", "ACK observed for isochronous IN; ISO has no handshake")
        else
          `uvm_warning("EP_MODEL", "unexpected ACK released by DUT")
        n_unexp++;
      end
    end
    else begin
      `uvm_warning("EP_MODEL", $sformatf("unexpected rx_pid %04b", pid)) n_unexp++;
    end
    ->state_chg;
  endfunction

  protected function void rx_stream_step();
    if (rx_cur == null && rx_wait == null && rx_pend.size() > 0) begin
      rx_wait = rx_pend.pop_front(); rx_wait.wait_cnt = 0;     // the packet streamed next is the oldest released one
    end
    if (rx_cur != null) begin
      if (vif.payload_out_valid) rx_collect_byte();
    end
    else if (rx_wait != null) begin
      // The first payload byte may come a few clocks after the packet is released.
      // It is a zero-length packet only if none shows up before the next packet
      // (see rx_path) or within rx_pay_wait_max clocks.
      if (vif.payload_out_valid) start_stream();
      else if (++rx_wait.wait_cnt > rx_pay_wait_max) close_waiting();
    end
  endfunction

  protected function void start_stream();
    if (!rx_wait.decided) decide_rx(rx_wait);
    rx_cur = rx_wait; rx_wait = null;
    rx_collect_byte();
  endfunction

  protected function void close_waiting();         // the waiting packet had no payload (zero-length, or corrupted)
    ep_rx_ctx x = rx_wait;
    rx_wait = null;
    finish_rx(x);
  endfunction

  // Accept decision of a packet: halt, toggle, room. Taken in the cycle of the PID, or, when an earlier packet
  // is still streaming, when that one is finished.
  protected function void decide_rx(ep_rx_ctx x);
    x.toggle_ok = toggle_matches(out_ep[x.pkt.ep], x.pkt.pid);
    x.accept    = calc_accept_for(x.pkt.ep, x.pkt.pid, x.cur_setup, x.addr_ok, x.valid);
    x.decided   = 1;
  endfunction

  protected function void rx_collect_byte();
    // payload_out_valid qualifies payload_out and payload_out_last.
    // The final byte is collected before the packet is closed.
    if (vif.payload_out_valid) begin
      ep_rx_ctx x = rx_cur;
      rx_byte_taken = 1;
      x.pkt.data.push_back(vif.payload_out);
      // The endpoint buffer fills byte by byte while the payload streams, so the space it reports
      // (endpoint_space_available / endpoint_nyet) already drops during the packet.
      if (x.accept && x.addr_ok && !x.setup_data && !x.corrupt) begin
        out_ep[x.pkt.ep].used++; ->state_chg;
      end
      `uvm_info("RXC_DBG", $sformatf("t=%0t byte=%02h last=%0b n=%0d pid=%04b ep=%0d",
                $time, vif.payload_out, vif.payload_out_last, x.pkt.data.size(), x.pkt.pid, x.pkt.ep), UVM_LOW)
      if (vif.payload_out_last) begin
        rx_cur = null;
        finish_rx(x);
        if (rx_wait != null && !rx_wait.decided) decide_rx(rx_wait);
      end
    end
  endfunction

  protected function void finish_rx(ep_rx_ctx x);
    ep_pkt rx_pkt = x.pkt;
    ep_ctx c = out_ep[rx_pkt.ep];
    if (!x.decided) decide_rx(x);
    if (x.setup_data) return;                    // SETUP bytes arrive on setup_*, not payload_out
    if (x.corrupt) begin                         // corrupted on purpose: not accepted, toggle not touched
      x.corrupt = 0;
      if (rx_pkt.data.size() != 0)
        `uvm_error("EP_MODEL", $sformatf("ep%0d: DUT delivered %0d payload bytes of a corrupted OUT packet",
                                         rx_pkt.ep, rx_pkt.data.size()))
      n_out_drop++; ->state_chg; return;
    end
    if (!x.addr_ok) begin n_out_drop++; ->state_chg; return; end
    if (!data_pid_legal(c, rx_pkt.pid)) begin
      `uvm_warning("EP_MODEL", $sformatf("illegal DATA PID %04b for ep%0d type=%s speed=%0b",
                                           rx_pkt.pid, rx_pkt.ep, c.typ.name(), vif.speed))
      n_out_drop++; ->state_chg; return;
    end
    if (!x.accept) begin
      if (c.halted) ;                              // DUT answers STALL
      else if (!x.toggle_ok) n_out_dup++;         // duplicate: ACKed, discarded, toggle kept (8.6.4)
      else n_out_drop++;                           // NAK case
      ->state_chg; return;
    end
    if (rx_pkt.data.size() > c.mps) begin         // beyond wMaxPacketSize: must not be taken (5.8.3)
      `uvm_error("EP_MODEL", $sformatf("ep%0d OUT packet %0d bytes > mps %0d",
                                       rx_pkt.ep, rx_pkt.data.size(), c.mps))
      c.used -= rx_pkt.data.size();
      n_out_drop++; ->state_chg; return;
    end
    c.q.push_back(rx_pkt);                        // c.used was counted while the bytes streamed
    // BULK/INT/CTRL: advance DATA toggle only for accepted packet.
    // ISO: no handshake and no DATA toggle tracking (USB 2.0 isochronous rules).
    if (c.typ != EP_ISO && check_toggle) c.toggle = ~c.toggle;
    n_out_ok++;
    if (rx_pkt.ep == 0 && ctrl_out_data_pending) begin
      ctrl_out_received += rx_pkt.data.size();
      if (ctrl_out_received >= ctrl_out_expected) begin
        ctrl_out_data_pending = 0;
        queue_in_zlp(0);
        `uvm_info("EP_MODEL", $sformatf("Control OUT data complete: %0d bytes; queued IN status DATA1 ZLP", ctrl_out_received), UVM_MEDIUM)
      end
    end
    ap_out.write(rx_pkt);
    if (auto_drain || x.drain) begin ep_pkt d; void'(pop_out_pkt(rx_pkt.ep, d)); end
    ->state_chg;
  endfunction

  // ---- SETUP data: 8 bytes on setup_data/valid/last --------------------------

  protected function void on_setup_byte();
    int unsigned count;

    if (setup_discard || setup_complete)
      return;

    if (set_pkt == null) begin
      set_pkt = ep_pkt::type_id::create("setup_pkt");
      set_pkt.ep = cur_ep;
      set_pkt.is_setup = 1;
      set_pkt.pid = PID_DATA0;
      set_pkt.t = $time;
    end

    // One setup_valid event represents exactly one SETUP payload byte.
    set_pkt.data.push_back(vif.setup_data);
    count = set_pkt.data.size();

    if (count > 8) begin
      `uvm_error("EP_MODEL",
        $sformatf("SETUP payload overflow: received byte %0d (maximum 8)", count))
      set_pkt = null;
      setup_discard = 1;
      return;
    end

    if (vif.setup_last) begin
      if (count != 8) begin
        `uvm_error("EP_MODEL",
          $sformatf("SETUP packet length %0d, expected exactly 8 bytes", count))
        set_pkt = null;
      end
      else begin
        `uvm_info("EP_MODEL", "Received complete 8-byte SETUP packet", UVM_MEDIUM)
        on_setup_done(set_pkt);
        set_pkt = null;
      end
      setup_complete = 1;
    end
    else if (count == 8) begin
      // Do not complete on byte count alone: wait for setup_last. If another
      // valid byte arrives first, the next call reports an overflow.
      `uvm_info("EP_MODEL", "Collected 8 SETUP bytes; waiting for setup_last", UVM_HIGH)
    end
  endfunction
  

    // Queue an arbitrary response as EP0-sized USB DATA packets.
  // The first packet after SETUP uses DATA1; on_in_ack() advances the toggle.
  protected function void queue_in_stream(int unsigned ep, bit [7:0] bytes[$]);
    bit [7:0] chunk[$];
    int unsigned offset, n, j, mps;
    if (ep > 15 || !in_ep[ep].init) begin
      `uvm_error("EP_MODEL", $sformatf("Cannot queue response on unconfigured EP%0d", ep))
      return;
    end
    mps = in_ep[ep].mps;
    if (mps == 0) begin
      `uvm_error("EP_MODEL", "Endpoint MPS is zero")
      return;
    end
    offset = 0;
    while (offset < bytes.size()) begin
      chunk.delete();
      n = bytes.size() - offset;
      if (n > mps) n = mps;
      for (j = 0; j < n; j++) chunk.push_back(bytes[offset+j]);
      queue_in_data(ep, chunk);
      offset += n;
    end
    if (bytes.size() == 0) queue_in_zlp(ep);
  endfunction

  protected function void build_device_descriptor(ref bit [7:0] d[$]);
    d.delete();
    d.push_back(8'h12); d.push_back(8'h01); // length, DEVICE
    d.push_back(8'h00); d.push_back(8'h02); // USB 2.00
    d.push_back(8'h00); d.push_back(8'h00); d.push_back(8'h00);
    d.push_back(8'h08);                     // bMaxPacketSize0; patched below by speed
    d.push_back(8'h34); d.push_back(8'h12); // example VID 1234
    d.push_back(8'h78); d.push_back(8'h56); // example PID 5678
    d.push_back(8'h00); d.push_back(8'h01); // bcdDevice 1.00
    d.push_back(8'h01); d.push_back(8'h02); d.push_back(8'h03);
    d.push_back(8'h01);                     // one configuration
    d[7] = (vif.speed == 2'b00) ? 8'd8 : 8'd64;
  endfunction

  // A 128-byte configuration descriptor for multi-packet/toggle testing.
  // It contains a configuration, interface, interrupt endpoint and
  // vendor-specific class descriptors. wTotalLength is exactly 128.
  protected function void build_configuration_descriptor(ref bit [7:0] d[$]);
    int unsigned k;
    d.delete();
    // Configuration descriptor (9 bytes).
    d.push_back(8'd9); d.push_back(8'h02);
    d.push_back(8'd128); d.push_back(8'd0); // wTotalLength = 128
    d.push_back(8'd1); d.push_back(8'd1); d.push_back(8'd0);
    d.push_back(8'h80); d.push_back(8'd50);
    // Interface descriptor (9 bytes): vendor-specific interface.
    d.push_back(8'd9); d.push_back(8'h04);
    d.push_back(8'd0); d.push_back(8'd0); d.push_back(8'd1);
    d.push_back(8'hFF); d.push_back(8'd0); d.push_back(8'd0); d.push_back(8'd0);
    // Interrupt IN endpoint 1, 8-byte packet.
    d.push_back(8'd7); d.push_back(8'h05); d.push_back(8'h81);
    d.push_back(8'h03); d.push_back(8'd8); d.push_back(8'd0);
    d.push_back((vif.speed == 2'b10) ? 8'd4 : 8'd10);
    // Vendor-specific class descriptors fill the descriptor to 128 bytes.
    // Each starts with bLength and bDescriptorType=0x24.
    for (k = 0; k < 6; k++) begin
      d.push_back(8'd16); d.push_back(8'h24);
      d.push_back(k[7:0]);
      d.push_back(8'hA0+k[7:0]); d.push_back(8'hA1+k[7:0]);
      d.push_back(8'hA2+k[7:0]); d.push_back(8'hA3+k[7:0]);
      d.push_back(8'hA4+k[7:0]); d.push_back(8'hA5+k[7:0]);
      d.push_back(8'hA6+k[7:0]); d.push_back(8'hA7+k[7:0]);
      d.push_back(8'hA8+k[7:0]); d.push_back(8'hA9+k[7:0]);
      d.push_back(8'hAA+k[7:0]); d.push_back(8'hAB+k[7:0]);
      d.push_back(8'hAC+k[7:0]);                 // 16th byte: bLength=16 must match
    end
    // 25 + 6*16 = 121 bytes; final 7-byte class descriptor completes 128.
    d.push_back(8'd7); d.push_back(8'h24); d.push_back(8'hFE);
    d.push_back(8'h11); d.push_back(8'h22); d.push_back(8'h33); d.push_back(8'h44);
  endfunction

  protected function void queue_get_descriptor(ep_pkt p);
    bit [7:0] desc[$];
    int unsigned requested, response_len, j;
    bit [7:0] dtype, dindex;
    if (p == null || p.data.size() != 8) return;
    dtype = p.data[3]; dindex = p.data[2];
    requested = {p.data[7],p.data[6]};
    case (dtype)
      8'h01: begin
        if (dindex != 0) begin
          `uvm_warning("EP_MODEL", "Unsupported DEVICE descriptor index")
          return;
        end
        build_device_descriptor(desc);
      end
      8'h02: begin
        if (dindex != 0) begin
          `uvm_warning("EP_MODEL", "Unsupported CONFIGURATION descriptor index")
          return;
        end
        build_configuration_descriptor(desc);
      end
      8'h03: begin
        // String descriptor zero: supported language ID list (English-US).
        if (dindex == 0) begin
          desc.push_back(8'd4); desc.push_back(8'h03);
          desc.push_back(8'h09); desc.push_back(8'h04);
        end
        else begin
          `uvm_warning("EP_MODEL", "Only string descriptor index zero is implemented")
          return;
        end
      end
      default: begin
        `uvm_warning("EP_MODEL", $sformatf("Unsupported descriptor type %02h", dtype))
        return;
      end
    endcase
    response_len = (requested < desc.size()) ? requested : desc.size();
    begin
      bit [7:0] response[$];
      for (j = 0; j < response_len; j++) response.push_back(desc[j]);
      queue_in_stream(p.ep, response);
    end
    `uvm_info("EP_MODEL",
      $sformatf("GET_DESCRIPTOR type=%02h: queued %0d/%0d bytes on EP%0d (MPS=%0d)",
                dtype, response_len, requested, p.ep, in_ep[p.ep].mps), UVM_MEDIUM)
  endfunction

  protected function void queue_standard_in_response(ep_pkt p);
    bit [7:0] response[$];
    bit [7:0] bm, req;
    int unsigned requested;
    if (p == null || p.data.size() != 8) return;
    bm = p.data[0]; req = p.data[1];
    requested = {p.data[7],p.data[6]};
    case (req)
      8'h06: queue_get_descriptor(p); // GET_DESCRIPTOR
      8'h08: begin // GET_CONFIGURATION
        response.push_back(configuration_value);
        if (requested == 0) response.delete();
        queue_in_stream(p.ep, response);
      end
      8'h00: begin // GET_STATUS (device/interface/endpoint basic status)
        response.push_back(8'h00); response.push_back(8'h00);
        while (response.size() > requested) void'(response.pop_back());
        queue_in_stream(p.ep, response);
      end
      default:
        `uvm_warning("EP_MODEL",
          $sformatf("Unsupported control IN request bRequest=%02h bmRequestType=%02h", req, bm))
    endcase
  endfunction

  protected function void on_setup_done(ep_pkt p);
    ep_ctx o = out_ep[p.ep];
    ep_ctx i = in_ep[p.ep];
    bit [7:0] bm, req;
    int unsigned wlen;

    if (!cur_addr_ok) begin
      `uvm_warning("EP_MODEL", "SETUP data delivered for a token addressed to another function")
      return;
    end
    o.halted = 0; i.halted = 0;
    o.toggle = 1; i.toggle = 1;
    o.q.delete(); o.used = 0;
    if (flush_in_on_setup) i.q.delete();
    ctrl_out_expected = 0; ctrl_out_received = 0;
    ctrl_out_data_pending = 0;
    pending_address_valid = 0;
    n_setup++;
    ap_setup.write(p);

    if (stall_ep0_after_setup) begin            // one shot: data and status stages answer STALL
      stall_ep0_after_setup = 0;
      o.halted = 1; i.halted = 1;
      ->state_chg;
      return;
    end

    if (p.ep != 0 || p.data.size() != 8) begin
      `uvm_warning("EP_MODEL", "SETUP request is not a valid EP0 eight-byte request")
      return;
    end
    bm = p.data[0]; req = p.data[1]; wlen = {p.data[7],p.data[6]};

    if (bm[7]) begin
      // Device-to-host request: prepare the data stage.
      if (preload_valid) begin
        bit [7:0] r[$];
        foreach (preload_q[k]) if (k < wlen) r.push_back(preload_q[k]);
        preload_valid = 0; preload_q.delete();
        queue_in_stream(p.ep, r);
      end
      else queue_standard_in_response(p);
      // Data ended on a packet boundary but the host asked for more: terminate with a ZLP.
      if (auto_ctrl_zlp && wlen != 0) begin
        int unsigned tot = 0;
        foreach (i.q[k]) tot += i.q[k].data.size();
        if (tot != 0 && (tot % i.mps) == 0 && tot < wlen) queue_in_zlp(p.ep);
      end
    end
    else if (wlen != 0) begin
      // Host-to-device data stage. Queue the IN status ZLP only after all
      // requested OUT data bytes have been accepted by finish_rx().
      ctrl_out_expected = wlen;
      ctrl_out_received = 0;
      ctrl_out_data_pending = 1;
    end
    else begin
      // No-data control request: status stage is IN DATA1 ZLP.
      if (req == 8'h05) begin // SET_ADDRESS takes effect only after status ACK.
        pending_address = p.data[2][6:0];
        pending_address_valid = 1;
      end
      else if (req == 8'h09) begin // SET_CONFIGURATION
        configuration_value = p.data[2];
      end
      queue_in_zlp(0);
    end
    ->state_chg;
  endfunction

  // ---- host ACK of an IN data packet ----------------------------------------
  protected function void on_in_ack();
    ep_ctx c = in_ep[cur_ep];
    ep_pkt p;
    if (c.q.size() == 0) begin
      `uvm_warning("EP_MODEL", "IN ACK with nothing queued") return;
    end
    p = c.q.pop_front();
    p.pid = in_pkt_pid;
    if (c.typ != EP_ISO) c.toggle = ~c.toggle;     // toggle only on ACK (8.6.2)
    in_resent = 0;
    n_in_ack++;
    if (cur_ep == 0 && p.data.size() == 0 && pending_address_valid) begin
      func_addr = pending_address;
      pending_address_valid = 0;
      `uvm_info("EP_MODEL", $sformatf("SET_ADDRESS committed: %0d", func_addr), UVM_MEDIUM)
    end
    ap_in.write(p);
  endfunction

  // ==========================================================================
  //  IN source: payload_request / payload_ready / payload_in*
  //
  //  payload_request is a ONE-CYCLE request pulse for the complete IN packet.
  //  It starts the endpoint-to-TX stream; it is NOT a per-byte request.
  //
  //  After the request pulse, stream all bytes in the queued packet:
  //    * payload_in_valid qualifies each byte.
  //    * payload_in remains stable while valid=1 and payload_ready=0.
  //    * Each byte transfers on a rising edge where valid && ready are high.
  //    * payload_in_last is asserted with valid for the final byte only.
  //
  //  payload_out_valid / payload_out_last are the opposite direction:
  //  they are DUT outputs for host OUT data and are sampled by rx_path().
  // ==========================================================================
  task tx_source();
    bit request_seen;

    request_seen = 0;
    forever begin
      @(posedge vif.clk);

      if (!vif.rst_n) begin
        request_seen = 0;
        vif.payload_in_valid <= 0;
        vif.payload_in_last  <= 0;
        vif.payload_in       <= '0;
      end
      else begin
        // One rising edge of payload_request launches one complete packet.
        if (!vif.payload_request)
          request_seen = 0;

        if (vif.payload_request && !request_seen && !in_serving) begin
          request_seen = 1;
          get_and_serve_in_packet();
        end
      end
    end
  endtask

  protected task get_and_serve_in_packet();
    bit [3:0] ep, qpid;
    ep_ctx    c;
    ep_pkt    p;
    int unsigned n, i;
    bit       aborted;

    get_query(ep, qpid);
    c = in_ep[ep];

    if (!c.init || c.halted || c.q.size() == 0) begin
      `uvm_warning("EP_MODEL",
        $sformatf("payload_request on ep%0d but endpoint has no IN data", ep))
      return;
    end

    p = c.q[0]; // Keep queued until host ACK; retries retransmit this packet.
    n = p.data.size();

    // TX_TOP generates a ZLP itself when send_zlp is asserted. No payload
    // bytes are driven by the endpoint model for an empty packet.
    if (n == 0)
      return;

    in_serving  = 1;
    in_wait_ack = 0;
    in_pkt_pid  = (c.typ == EP_ISO) ? PID_DATA0 :
                  (c.toggle ? PID_DATA1 : PID_DATA0);

    if (in_resent && in_sent_ep == ep)
      n_in_resend++;

    // Delay applies only before the first byte. payload_request may already
    // have returned low; that does not cancel the packet stream.
    wait_clks(rnd(in_req_delay_min, in_req_delay_max));

    aborted = 0;
    for (i = 0; i < n; i++) begin
      // Present the current byte and keep it stable until TX_TOP accepts it.
      vif.payload_in       <= p.data[i];
      vif.payload_in_valid <= 1'b1;
      vif.payload_in_last  <= (i == n - 1);

      do begin
        @(posedge vif.clk);
        if (!vif.rst_n) begin
          aborted = 1;
          break;
        end
      end while (!vif.payload_ready);

      if (aborted)
        break;

      // Byte accepted. For back-to-back transfers, update the data on the
      // following nonblocking assignment while keeping valid asserted.
      if (i != n - 1) begin
        int unsigned gap;
        gap = rnd(in_byte_gap_min, in_byte_gap_max);
        if (gap != 0) begin
          vif.payload_in_valid <= 0;
          vif.payload_in_last  <= 0;
          wait_clks(gap);
        end
      end
    end

    vif.payload_in_valid <= 0;
    vif.payload_in_last  <= 0;

    if (aborted) begin
      `uvm_info("EP_MODEL",
        $sformatf("IN packet stream on ep%0d aborted by reset", ep), UVM_MEDIUM)
    end
    else if (c.typ == EP_ISO) begin
      // Isochronous IN has no ACK handshake; retire after transmission.
      void'(c.q.pop_front());
      p.pid = in_pkt_pid;
      n_in_ack++;
      ap_in.write(p);
    end
    else begin
      // BULK/INT/CTRL retain the packet until host ACK. A repeated IN token
      // retransmits the same PID and payload. ISO was retired above and has
      // no ACK/retry handshake.
      in_wait_ack = 1;
      in_sent_ep  = ep;
      in_resent   = 1;
    end

    in_serving = 0;
    ->state_chg;
  endtask

  // ==========================================================================
  task run_main();
    do_reset();
    fork
      reset_watch();
      comb_driver();
      rx_path();
      tx_source();
    join_none
  endtask

  task run_phase(uvm_phase phase);
    super.run_phase(phase);
    run_main();
  endtask

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("EP_MODEL", $sformatf(
      "USB2 EP model [CTRL/BULK/INT/ISO] | OUT ok=%0d dup=%0d drop=%0d | SETUP=%0d | IN acked=%0d resend=%0d | unexpected=%0d",
      n_out_ok, n_out_dup, n_out_drop, n_setup, n_in_ack, n_in_resend, n_unexp), UVM_LOW)
  endfunction

endclass

`endif
