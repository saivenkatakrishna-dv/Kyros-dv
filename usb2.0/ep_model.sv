`ifndef EP_MODEL_SV
`define EP_MODEL_SV

// ============================================================================
// ep_model : USB 2.0 device-side endpoint logic ("endpoint top") around
//            protocol_layer_top.  Reactive, no sequencer.
//
//  Ports of the RTL top it uses
//    drives  : transaction_type, endpoint_stalled, payload_in/_valid/_last,
//              endpoint_space_available, endpoint_data_available,
//              transaction_per_frame, endpoint_nyet, send_zlp, ep_q_ok
//    samples : payload_request, payload_ready, endpoint_address, device_address,
//              payload_out/_valid/_last, setup_data/_valid/_last, speed
//    probes  : rx_pkt_valid, rx_pid  (DUT internal, tied in tb_top)
//
//  The top has no ep_accept port: the accept / drop decision of "block 10" is
//  taken inside this model in the cycle of rx_pkt_valid (halt, toggle, room).
// ============================================================================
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
  bit          use_tx_tt_enc     = 0;     // 0: USB bmAttributes encoding (RX interface); 1: TX document encoding
  bit          use_query_probe   = 0;     // optional early token probe; default uses set_target() from host BFM

  // ---------------- statistics ---------------------------------------------
  int unsigned n_out_ok, n_out_dup, n_out_drop, n_setup, n_in_ack, n_in_resend, n_unexp;

  // ---------------- internal state -----------------------------------------
  protected event        state_chg;
  protected bit [3:0]    tgt_ep;
  protected bit [3:0]    tgt_pid = PID_OUT;
  protected bit [3:0]    cur_pid;         // last released token
  protected bit [3:0]    cur_ep;
  protected bit          cur_valid, cur_setup, cur_addr_ok = 1;
  protected bit          nospace_roll;
  protected bit          in_wait_ack, in_serving, in_resent;
  protected bit [3:0]    in_pkt_pid;
  protected bit [3:0]    in_sent_ep;

  typedef enum {RX_IDLE, RX_WAIT_PAY, RX_COLLECT} rx_st_e;
  protected rx_st_e      rx_st;
  protected ep_pkt       rx_pkt;
  protected bit          rx_accept, rx_setup_data, rx_toggle_ok;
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

  function void set_func_addr(bit [6:0] a);
    func_addr = a; ->state_chg;
  endfunction

  function void set_halt(int unsigned ep, bit is_in, bit halt);
    ep_ctx c;
    if (ep > 15) `uvm_fatal("EP_MODEL", "set_halt endpoint out of range")
    c = is_in ? in_ep[ep] : out_ep[ep];
    c.halted = halt;
    if (!halt) c.toggle = 0;                  // ClearFeature(ENDPOINT_HALT) resets toggle (9.4.5)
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
    if (!use_tx_tt_enc) return t;
    case (t) EP_CTRL: return 2'b00; EP_BULK: return 2'b01; EP_INT: return 2'b10; default: return 2'b11; endcase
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
    if (force_space >= 0) return force_space[0] && !nospace_roll;
    return (free_bytes(c) >= c.mps) && !nospace_roll;
  endfunction

  // Accept decision for the data packet released by rx_pkt_valid:
  //   not halted && PID matches toggle && room.  Toggle mismatch -> discard but DUT still ACKs (8.6.4).
  protected function bit calc_accept(bit [3:0] pid);
    ep_ctx c = out_ep[cur_ep];
    if (!cur_valid || !cur_addr_ok) return 0;
    if (!c.init) return 0;
    if (cur_setup) return (c.typ == EP_CTRL);       // SETUP is only for a control endpoint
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
    cur_valid = 0; cur_setup = 0; cur_pid = 0; cur_ep = 0; cur_addr_ok = 1; nospace_roll = 0;
    in_wait_ack = 0; in_resent = 0; rx_st = RX_IDLE; rx_pkt = null; set_pkt = null;
    last_setup_sample_time = 0;
    setup_sample_time_valid = 0;
    setup_complete = 0;
    setup_discard = 0;
    vif.payload_in_valid <= 0; vif.payload_in_last <= 0; vif.payload_in <= '0;
    ->state_chg;
  endfunction

  task reset_watch();
    forever begin
      @(negedge vif.rst_n);
      do_reset();
    end
  endtask

  // ==========================================================================
  //  Combinational answers: ep_q_ok, transaction_type, status
  // ==========================================================================
  task comb_driver();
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

    if (eff_pid == PID_SETUP)
      vif.ep_q_ok <= co.init && (co.typ == EP_CTRL);
    else if (eff_pid == PID_PING)
      vif.ep_q_ok <= is_hs() && co.init && (co.typ inside {EP_CTRL, EP_BULK});
    else
      vif.ep_q_ok <= dir_in ? ci.init : co.init;
    vif.transaction_type <= tt_code(cs.typ);
    vif.transaction_per_frame <= trans_per_frame;
    vif.endpoint_stalled <= (eff_pid == PID_SETUP) ? 1'b0 : (cs.init && cs.halted);

    space = (force_space >= 0) ? force_space[0] : ((free_bytes(co) >= co.mps) && !nospace_roll);
    vif.endpoint_space_available <= space;

    avail = (force_data >= 0) ? force_data[0]
          : (ci.init && ci.q.size() > 0 && ci.q[0].data.size() > 0);
    vif.endpoint_data_available <= avail;
    vif.send_zlp                <= ci.init && ci.q.size() > 0 && ci.q[0].data.size() == 0;

    // NYET: HS bulk/control OUT only (8.5.1).  Length unknown when the handshake is chosen -> worst case.
    nyet = is_hs() && !dir_in && (eff_pid == PID_OUT) && co.init &&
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
      if (!vif.rst_n) continue;

      if (rx_st != RX_IDLE)
        rx_stream_step();

      if (vif.rx_pkt_valid)
        on_pid(vif.rx_pid);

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

    if (rx_st != RX_IDLE) begin
      `uvm_warning("EP_MODEL", "new packet released while OUT payload still streaming - payload dropped")
      rx_st = RX_IDLE; n_out_drop++;
    end

    if (is_token(pid)) begin
      cur_pid = pid; cur_ep = vif.endpoint_address; cur_valid = 1;
      cur_setup   = (pid == PID_SETUP);
      cur_addr_ok = !check_addr || (vif.device_address == func_addr);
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
                                        vif.device_address, func_addr), UVM_HIGH)
      if (pid == PID_SETUP && cur_addr_ok &&
          (cur_ep != 0 || !out_ep[cur_ep].init || out_ep[cur_ep].typ != EP_CTRL))
        `uvm_error("EP_MODEL", $sformatf("SETUP must target control endpoint zero, got ep%0d", cur_ep))
      if (pid == PID_IN && cur_addr_ok && !in_serving) begin
        ep_ctx c = in_ep[cur_ep];
        // zero-length head packet: DUT sends the ZLP itself (send_zlp), host ACK retires it
        if (c.init && !c.halted && c.q.size() > 0 && c.q[0].data.size() == 0) begin
          in_wait_ack = 1; in_pkt_pid = c.toggle ? PID_DATA1 : PID_DATA0;
        end
      end
    end
    else if (is_data(pid)) begin
      if (cur_valid && (cur_pid == PID_OUT || cur_pid == PID_SETUP)) begin
        rx_pkt = ep_pkt::type_id::create("out_pkt");
        rx_pkt.ep = cur_ep; rx_pkt.pid = pid; rx_pkt.is_in = 0; rx_pkt.is_setup = cur_setup; rx_pkt.t = $time;
        rx_setup_data = cur_setup;
        rx_toggle_ok  = toggle_matches(out_ep[cur_ep], pid);
        rx_accept     = calc_accept(pid);
        rx_st         = RX_WAIT_PAY;
      end
      else begin
        `uvm_warning("EP_MODEL", $sformatf("data PID %04b without OUT/SETUP token", pid)) n_unexp++;
      end
    end
    else if (pid == PID_ACK) begin
      if (cur_valid && cur_pid == PID_IN && was_wait && cur_addr_ok) on_in_ack();
      else begin `uvm_warning("EP_MODEL", "unexpected ACK released by DUT") n_unexp++; end
    end
    else begin
      `uvm_warning("EP_MODEL", $sformatf("unexpected rx_pid %04b", pid)) n_unexp++;
    end
    ->state_chg;
  endfunction

  protected function void rx_stream_step();
    case (rx_st)
      RX_WAIT_PAY: begin
        if (vif.payload_out_valid) begin rx_st = RX_COLLECT; rx_collect_byte(); end
        else finish_rx();                         // no payload byte: zero-length packet (or SETUP data)
      end
      RX_COLLECT:  if (vif.payload_out_valid) rx_collect_byte();
      default: ;
    endcase
  endfunction

  protected function void rx_collect_byte();
    rx_pkt.data.push_back(vif.payload_out);
    if (vif.payload_out_last) finish_rx();
  endfunction

  protected function void finish_rx();
    ep_ctx c = out_ep[rx_pkt.ep];
    rx_st = RX_IDLE;
    if (rx_setup_data) return;                    // SETUP bytes arrive on setup_*, not payload_out
    if (!cur_addr_ok) begin n_out_drop++; ->state_chg; return; end
    if (!data_pid_legal(c, rx_pkt.pid)) begin
      `uvm_warning("EP_MODEL", $sformatf("illegal DATA PID %04b for ep%0d type=%s speed=%0b",
                                           rx_pkt.pid, rx_pkt.ep, c.typ.name(), vif.speed))
      n_out_drop++; ->state_chg; return;
    end
    if (!rx_accept) begin
      if (c.halted) ;                              // DUT answers STALL
      else if (!rx_toggle_ok) n_out_dup++;         // duplicate: ACKed, discarded, toggle kept (8.6.4)
      else n_out_drop++;                           // NAK case
      ->state_chg; return;
    end
    if (rx_pkt.data.size() > c.mps) begin         // beyond wMaxPacketSize: must not be taken (5.8.3)
      `uvm_error("EP_MODEL", $sformatf("ep%0d OUT packet %0d bytes > mps %0d",
                                       rx_pkt.ep, rx_pkt.data.size(), c.mps))
      n_out_drop++; ->state_chg; return;
    end
    c.q.push_back(rx_pkt);
    c.used += rx_pkt.data.size();
    if (c.typ != EP_ISO && check_toggle) c.toggle = ~c.toggle;   // toggle only on accepted data (8.6.2)
    n_out_ok++;
    ap_out.write(rx_pkt);
    if (auto_drain) begin ep_pkt d; void'(pop_out_pkt(rx_pkt.ep, d)); end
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
  

    // Prepare the response for a standard GET_DESCRIPTOR(Device) request.
  // This model currently supplies a default 18-byte USB device descriptor.
  // The descriptor is split into EP0-sized packets when necessary; each
  // packet is queued separately so the existing ACK/toggle logic is reused.
  protected function void queue_device_descriptor(ep_pkt p);
    bit [7:0] desc[$];
    bit [7:0] chunk[$];
    int unsigned requested_length;
    int unsigned response_length;
    int unsigned offset;
    int unsigned chunk_length;
    int unsigned j;

    if (p == null || p.data.size() != 8) begin
      `uvm_error("EP_MODEL", "GET_DESCRIPTOR received without an 8-byte SETUP request")
      return;
    end

    // Only standard, device-recipient GET_DESCRIPTOR(Device, index 0)
    // is implemented by this default endpoint model.
    if (p.data[0] != 8'h80 || p.data[1] != 8'h06 ||
        p.data[3] != 8'h01 || p.data[2] != 8'h00) begin
      `uvm_warning("EP_MODEL",
        $sformatf("Unsupported GET_DESCRIPTOR request: bmRequestType=%02h bRequest=%02h wValue=%02h%02h",
                  p.data[0], p.data[1], p.data[3], p.data[2]))
      return;
    end

    // Default USB 2.0 device descriptor. Replace VID/PID and string indices
    // with values matching the device configuration used by your project.
    desc.push_back(8'h12); // bLength
    desc.push_back(8'h01); // bDescriptorType = DEVICE
    desc.push_back(8'h00); // bcdUSB[7:0] = 2.00
    desc.push_back(8'h02); // bcdUSB[15:8]
    desc.push_back(8'h00); // bDeviceClass
    desc.push_back(8'h00); // bDeviceSubClass
    desc.push_back(8'h00); // bDeviceProtocol
    desc.push_back(8'h40); // bMaxPacketSize0 = 64 (FS/HS)
    desc.push_back(8'h34); // idVendor[7:0] - example VID 0x1234
    desc.push_back(8'h12); // idVendor[15:8]
    desc.push_back(8'h78); // idProduct[7:0] - example PID 0x5678
    desc.push_back(8'h56); // idProduct[15:8]
    desc.push_back(8'h00); // bcdDevice[7:0] = 1.00
    desc.push_back(8'h01); // bcdDevice[15:8]
    desc.push_back(8'h01); // iManufacturer
    desc.push_back(8'h02); // iProduct
    desc.push_back(8'h03); // iSerialNumber
    desc.push_back(8'h01); // bNumConfigurations

    requested_length = {p.data[7], p.data[6]};
    response_length  = (requested_length < desc.size()) ? requested_length : desc.size();

    if (response_length == 0) begin
      `uvm_info("EP_MODEL", "GET_DESCRIPTOR requested zero bytes; no IN data queued", UVM_MEDIUM)
      return;
    end

    if (!in_ep[p.ep].init || in_ep[p.ep].mps == 0) begin
      `uvm_error("EP_MODEL", $sformatf("EP%0d IN endpoint is not initialized", p.ep))
      return;
    end

    // Queue packet-sized chunks. For the current 18-byte descriptor and
    // Full-Speed EP0 MPS=64, this creates one DATA1 packet.
    offset = 0;
    while (offset < response_length) begin
      chunk.delete();
      chunk_length = response_length - offset;
      if (chunk_length > in_ep[p.ep].mps)
        chunk_length = in_ep[p.ep].mps;
      for (j = 0; j < chunk_length; j++)
        chunk.push_back(desc[offset + j]);
      queue_in_data(p.ep, chunk);
      offset += chunk_length;
    end

    `uvm_info("EP_MODEL",
      $sformatf("GET_DESCRIPTOR(Device): queued %0d of %0d requested bytes on EP%0d (MPS=%0d)",
                response_length, requested_length, p.ep, in_ep[p.ep].mps),
      UVM_MEDIUM)
  endfunction

  protected function void on_setup_done(ep_pkt p);
      ep_ctx o = out_ep[p.ep];
      ep_ctx i = in_ep[p.ep];

      if (!cur_addr_ok) begin
        `uvm_warning("EP_MODEL",
          "DUT delivered SETUP data for a token addressed to another function")
        return;
      end

      // A valid SETUP clears the control endpoint halt condition.
      o.halted = 0;
      i.halted = 0;

      // After SETUP, both control endpoint data toggles start at DATA1.
      o.toggle = 1;
      i.toggle = 1;

      // Clear previous endpoint data.
      o.q.delete();
      o.used = 0;

      if (flush_in_on_setup)
        i.q.delete();

      n_setup++;

      // Notify the environment/application about the received SETUP.
      ap_setup.write(p);

      // For a no-data control request (wLength = 0),
      // the status stage is an IN DATA1 zero-length packet.
      if ((p.ep == 0) &&
          (p.data.size() == 8) &&
          (p.data[6] == 8'h00) &&
          (p.data[7] == 8'h00)) begin

        // No-data control request: status stage is IN DATA1 ZLP.
        queue_in_zlp(0);

        `uvm_info("EP_MODEL",
          "No-data SETUP request detected: queued EP0 IN status ZLP",
          UVM_MEDIUM)
      end
      else if ((p.ep == 0) && (p.data.size() == 8) &&
               (p.data[0] == 8'h80) && (p.data[1] == 8'h06)) begin
        // Data-stage control IN request: prepare the requested descriptor.
        queue_device_descriptor(p);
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
    ap_in.write(p);
  endfunction

  // ==========================================================================
  //  IN source: payload_request / payload_ready / payload_in*
  // ==========================================================================
  task tx_source();
    forever begin
      @(posedge vif.clk);
      if (!vif.rst_n) continue;
      if (vif.payload_request) begin
        bit [3:0] ep, qpid;
        get_query(ep, qpid);
        if (!(in_ep[ep].init && in_ep[ep].q.size() != 0 && in_ep[ep].q[0].data.size() == 0))
          serve_in();
      end
    end
  endtask

  protected function bit tx_abort();
    return !vif.rst_n || !vif.payload_request;
  endfunction

  protected task serve_in();
    bit [3:0] ep, qpid;
    ep_ctx    c;
    ep_pkt    p;
    int unsigned n, i;
    bit       aborted = 0;

    get_query(ep, qpid);
    c = in_ep[ep];
    if (!c.init || c.halted || c.q.size() == 0) begin
      `uvm_warning("EP_MODEL", $sformatf("payload_request on ep%0d with no data to send", ep))
      while (vif.payload_request && vif.rst_n) @(posedge vif.clk);
      return;
    end

    in_serving  = 1;
    in_wait_ack = 0;
    p = c.q[0];                                    // head stays queued until the host ACKs
    n = p.data.size();
    in_pkt_pid = (c.typ == EP_ISO) ? PID_DATA0 : (c.toggle ? PID_DATA1 : PID_DATA0);
    if (in_resent && in_sent_ep == ep) n_in_resend++;
    wait_clks(rnd(in_req_delay_min, in_req_delay_max));

    for (i = 0; i < n; i++) begin
      if (tx_abort()) begin aborted = 1; break; end
      vif.payload_in       <= p.data[i];
      vif.payload_in_valid <= 1;
      vif.payload_in_last  <= (i == n - 1);
      do begin
        @(posedge vif.clk);
        if (tx_abort()) begin aborted = 1; break; end
      end while (!vif.payload_ready);              // transfer: valid && ready at the edge
      if (aborted) break;
      if (i != n - 1) begin
        int unsigned g = rnd(in_byte_gap_min, in_byte_gap_max);
        if (g > 0) begin vif.payload_in_valid <= 0; vif.payload_in_last <= 0; wait_clks(g); end
      end
    end

    vif.payload_in_valid <= 0;
    vif.payload_in_last  <= 0;
    if (aborted) begin
      `uvm_info("EP_MODEL", $sformatf("IN transfer on ep%0d aborted by DUT", ep), UVM_MEDIUM)
    end
    else if (c.typ == EP_ISO) begin                // no handshake in isochronous (8.5.5)
      void'(c.q.pop_front()); p.pid = in_pkt_pid; n_in_ack++; ap_in.write(p);
    end
    else begin
      in_wait_ack = 1; in_sent_ep = ep; in_resent = 1;
    end
    in_serving = 0;
    while (vif.payload_request && vif.rst_n) @(posedge vif.clk);
    ->state_chg;
  endtask

  // ==========================================================================
  task run();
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
    run();
  endtask

  function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    `uvm_info("EP_MODEL", $sformatf(
      "OUT ok=%0d dup=%0d drop=%0d | SETUP=%0d | IN acked=%0d resend=%0d | unexpected=%0d",
      n_out_ok, n_out_dup, n_out_drop, n_setup, n_in_ack, n_in_resend, n_unexp), UVM_LOW)
  endfunction

endclass

`endif



