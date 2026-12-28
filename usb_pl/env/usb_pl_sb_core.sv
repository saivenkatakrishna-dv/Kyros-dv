//==============================================================================
// usb_pl_sb_core.sv  --  cycle based USB 2.0 protocol-layer reference checker
//
// Pure SystemVerilog (no UVM) so that it can be unit tested stand-alone.
// usb_pl_scoreboard.sv wraps it into a UVM scoreboard.
//
// WHAT IT DOES
//   Every clock the caller copies the PHY-side and the endpoint-side signals of
//   protocol_layer_top into the public "sampled" fields and calls step().
//   The core re-assembles the host packets (rx_*) and the device packets
//   (tx_*), decodes them independently of the RTL (own CRC5 / CRC16 / PID code),
//   predicts what a USB 2.0 device must answer (USB 2.0 spec chapter 8,
//   tables 8-1 .. 8-9, sections 8.4 - 8.6, 7.1.18 - 7.1.19) and compares the
//   DUT behaviour with the prediction.  The prediction is built from the
//   endpoint-side inputs that the DUT sees (endpoint_stalled, space/data
//   available, nyet, send_zlp, underrun, device_address, endpoint_enable, ...).
//
// SCOPE   all three speeds (LS / FS / HS), all four transfer types
//         (control, bulk, interrupt, isochronous), SOF, PING, NYET,
//         data toggle, retry, ZLP, underrun, high-bandwidth isochronous PIDs.
//
// Every rule has an ID (the first argument of chk()).  The ID list is in
// the verification guide, section 9 and is printed with its pass/fail count at the end.
//==============================================================================

//------------------------------------------------------------------------------
// constants
//------------------------------------------------------------------------------
localparam bit [3:0] SB_PID_OUT   = 4'b0001;
localparam bit [3:0] SB_PID_IN    = 4'b1001;
localparam bit [3:0] SB_PID_SOF   = 4'b0101;
localparam bit [3:0] SB_PID_SETUP = 4'b1101;
localparam bit [3:0] SB_PID_DATA0 = 4'b0011;
localparam bit [3:0] SB_PID_DATA1 = 4'b1011;
localparam bit [3:0] SB_PID_DATA2 = 4'b0111;
localparam bit [3:0] SB_PID_MDATA = 4'b1111;
localparam bit [3:0] SB_PID_ACK   = 4'b0010;
localparam bit [3:0] SB_PID_NAK   = 4'b1010;
localparam bit [3:0] SB_PID_STALL = 4'b1110;
localparam bit [3:0] SB_PID_NYET  = 4'b0110;
localparam bit [3:0] SB_PID_PING  = 4'b0100;

localparam int SB_LS = 0, SB_FS = 1, SB_HS = 2;                  // index of speed
localparam int SB_T_CTRL = 0, SB_T_ISO = 1, SB_T_BULK = 2, SB_T_INT = 3; // transaction_type

typedef enum {SB_C_BAD, SB_C_TOKEN, SB_C_SOF, SB_C_PING, SB_C_DATA, SB_C_HS, SB_C_SPECIAL} sb_cls_e;
typedef enum {PE_SILENT, PE_IN, PE_OUT, PE_SETUP, PE_PING} sb_pe_e;

//------------------------------------------------------------------------------
// independent CRC / PID helpers (USB 2.0 spec 8.3.5 and 8.3.6)
//------------------------------------------------------------------------------
// CRC5: x^5 + x^2 + 1, seed 11111b, input LSB first, result complemented.
// d = {endpoint[3:0], address[6:0]}  (or the 11 bit frame number of an SOF)
// The register is kept bit-reflected (shift right, polynomial 14h) so that the
// returned value is the CRC5 field exactly as it appears in token byte 2 [7:3].
function automatic bit [4:0] sb_crc5(input bit [10:0] d);
  bit [4:0] c;
  bit       fb;
  c = 5'h1F;
  for (int i = 0; i < 11; i++) begin
    fb = c[0] ^ d[i];
    c  = c >> 1;
    if (fb) c = c ^ 5'h14;
  end
  return ~c;
endfunction

// CRC16: x^16 + x^15 + x^2 + 1, seed FFFFh, input LSB first, result complemented.
function automatic bit [15:0] sb_crc16(input byte unsigned d[$], input int unsigned first, input int unsigned count);
  bit [15:0] c;
  bit        fb;
  c = 16'hFFFF;
  for (int unsigned i = 0; i < count; i++) begin
    for (int k = 0; k < 8; k++) begin
      fb = c[0] ^ d[first + i][k];
      c  = c >> 1;
      if (fb) c = c ^ 16'hA001;
    end
  end
  return ~c;
endfunction

function automatic string sb_pid_name(bit [3:0] p);
  case (p)
    SB_PID_OUT:   return "OUT";
    SB_PID_IN:    return "IN";
    SB_PID_SOF:   return "SOF";
    SB_PID_SETUP: return "SETUP";
    SB_PID_DATA0: return "DATA0";
    SB_PID_DATA1: return "DATA1";
    SB_PID_DATA2: return "DATA2";
    SB_PID_MDATA: return "MDATA";
    SB_PID_ACK:   return "ACK";
    SB_PID_NAK:   return "NAK";
    SB_PID_STALL: return "STALL";
    SB_PID_NYET:  return "NYET";
    SB_PID_PING:  return "PING";
    default:      return $sformatf("PID_%04b", p);
  endcase
endfunction

//------------------------------------------------------------------------------
// small data classes
//------------------------------------------------------------------------------
class sb_epsnap;                      // endpoint-side inputs that decide a response
  bit [1:0]  tt;                      // transaction_type: 0 ctrl, 1 iso, 2 bulk, 3 int
  bit        stalled, space, avail, nyet, zlp, underrun, addr_valid;
  bit [1:0]  tpf;
  bit [6:0]  dev_addr;
  bit [15:0] en;
  function sb_epsnap copy();
    sb_epsnap c = new();
    c.tt = tt; c.stalled = stalled; c.space = space; c.avail = avail; c.nyet = nyet;
    c.zlp = zlp; c.underrun = underrun; c.addr_valid = addr_valid; c.tpf = tpf;
    c.dev_addr = dev_addr; c.en = en;
    return c;
  endfunction
  function bit differs(sb_epsnap o);
    return (tt != o.tt) || (stalled != o.stalled) || (space != o.space) || (avail != o.avail) ||
           (nyet != o.nyet) || (zlp != o.zlp) || (underrun != o.underrun);
  endfunction
endclass

class sb_pkt;                         // one packet collected from the bus
  byte unsigned b[$];
  longint unsigned sop_cyc, eop_cyc;
  bit [1:0]  speed;
  bit [3:0]  errs;                    // PHY error flags seen while the packet was active
  bit        err_tail;                // flag seen only in the extra rx_active clock
  bit        aborted;                 // rx_active dropped without rx_eop
  bit        nosop;                   // first byte arrived without rx_sop
  sb_epsnap  snap;                    // endpoint side at the end of the packet
  // decoded
  bit        pid_ok;
  bit [3:0]  pid;
  sb_cls_e   cls;
  bit        shape_ok;                // length fits the packet class
  bit        crc_ok;
  bit [6:0]  addr;
  bit [3:0]  ep;
  bit [10:0] frame;
  byte unsigned pay[$];

  function bit clean();
    return (errs == 4'b0) && !aborted && !nosop;
  endfunction

  function void decode();
    int unsigned n;
    n = b.size();
    pid_ok = 0; cls = SB_C_BAD; shape_ok = 0; crc_ok = 0; pay.delete();
    if (n == 0) return;
    pid    = b[0][3:0];
    pid_ok = (b[0][7:4] == ~b[0][3:0]);
    case (pid[1:0])
      2'b01: begin                                     // token or SOF
        cls      = (pid == SB_PID_SOF) ? SB_C_SOF : SB_C_TOKEN;
        shape_ok = (n == 3);
      end
      2'b11: begin                                     // data
        cls      = SB_C_DATA;
        shape_ok = (n >= 3);
      end
      2'b10: begin                                     // handshake
        cls      = SB_C_HS;
        shape_ok = (n == 1);
      end
      default: begin                                   // special: PING, SPLIT, ERR, reserved
        if (pid == SB_PID_PING) begin cls = SB_C_PING; shape_ok = (n == 3); end
        else                    begin cls = SB_C_SPECIAL; shape_ok = 1; end
      end
    endcase
    if ((cls == SB_C_TOKEN || cls == SB_C_SOF || cls == SB_C_PING) && n == 3) begin
      addr  = b[1][6:0];
      ep    = {b[2][2:0], b[1][7]};
      frame = {b[2][2:0], b[1]};
      crc_ok = (b[2][7:3] == sb_crc5(frame));
    end
    if (cls == SB_C_DATA && n >= 3) begin
      for (int unsigned i = 1; i + 2 < n; i++) pay.push_back(b[i]);
      crc_ok = ({b[n-1], b[n-2]} == sb_crc16(b, 1, n - 3));
    end
    if (cls == SB_C_HS || cls == SB_C_SPECIAL) crc_ok = 1;
  endfunction

  function string str();
    string s;
    s = $sformatf("%s", b.size() ? sb_pid_name(b[0][3:0]) : "EMPTY");
    if (cls == SB_C_TOKEN || cls == SB_C_PING) s = {s, $sformatf(" addr=%0d ep=%0d", addr, ep)};
    if (cls == SB_C_SOF)  s = {s, $sformatf(" frame=%0d", frame)};
    if (cls == SB_C_DATA) s = {s, $sformatf(" len=%0d", pay.size())};
    s = {s, " bytes="};
    foreach (b[i]) if (i < 12) s = {s, $sformatf("%02h ", b[i])};
    if (b.size() > 12) s = {s, "..."};
    return s;
  endfunction
endclass

class sb_evt;                         // data / event delivered to or from the endpoint side
  bit [3:0]     ep;
  byte unsigned d[$];
  longint unsigned cyc;
endclass

class sb_allow;                       // set of legal DUT answers
  bit        none, ack, nak, stall, nyet, data;
  bit [15:0] dpids;                   // allowed data PIDs (bit index = PID nibble)
  bit        zlp_only, nonzlp_only, payload_chk, corrupt_ok, relaxed;
  string     why;
  function void merge(sb_allow o);
    none |= o.none; ack |= o.ack; nak |= o.nak; stall |= o.stall; nyet |= o.nyet; data |= o.data;
    dpids |= o.dpids;
    zlp_only    = zlp_only && o.zlp_only;
    nonzlp_only = nonzlp_only && o.nonzlp_only;
    corrupt_ok |= o.corrupt_ok; relaxed |= o.relaxed;
  endfunction
  function string str();
    string s = "{";
    if (none)  s = {s, "none "};
    if (ack)   s = {s, "ACK "};
    if (nak)   s = {s, "NAK "};
    if (stall) s = {s, "STALL "};
    if (nyet)  s = {s, "NYET "};
    if (data) begin
      s = {s, "DATA("};
      for (int i = 0; i < 16; i++) if (dpids[i]) s = {s, sb_pid_name(i[3:0]), " "};
      s = {s, zlp_only ? "zlp" : (nonzlp_only ? "non-zlp" : "")};
      s = {s, ") "};
    end
    return {s, "} ", why};
  endfunction
endclass

class sb_exp;                         // what the DUT must do after the last host packet
  sb_pe_e    kind;
  longint unsigned ref_cyc;           // rx_eop cycle of the host packet
  bit [3:0]  ep;
  bit [1:0]  speed;
  sb_epsnap  a;                       // endpoint snapshot at rx_eop
  string     why;
  bit        done, started;
  // OUT / SETUP data information
  bit [3:0]  dpid;
  byte unsigned pay[$];
  bit        oversize, ambig;
endclass

class sb_pend;                        // OUT / SETUP token waiting for its DATA packet
  bit valid, ignored;
  bit [3:0] pid, ep;
  longint unsigned eop_cyc;
  sb_epsnap snap;
endclass

class sb_ackw;                        // IN DATA packet waiting for the host ACK / last IN data per endpoint
  bit valid;
  bit [3:0] ep, pid;
  byte unsigned pay[$];
  longint unsigned end_cyc;
endclass

//------------------------------------------------------------------------------
// the checker
//------------------------------------------------------------------------------
// functional coverage hooks.  The core only calls these; usb_pl_cov.sv (a subclass with the covergroups) is
// plugged in by the UVM scoreboard.  Without it (cov == null, e.g. the stand-alone self test) nothing happens.
//------------------------------------------------------------------------------
typedef enum int {IG_ADDR = 0, IG_DISABLED, IG_PING_NOT_HS, IG_BAD_TOKEN, IG_DATA_NO_TOKEN, IG_DATA_LATE,
                  IG_DATA_OTHER, IG_DATA_BAD} sb_ign_e;
typedef enum int {T_IN_FLIP = 0, T_OUT_FLIP, T_SETUP_RST, T_CLR, T_IN_RETRY, T_OUT_DUP} sb_tev_e;

class sb_cov_base;
  virtual function void host_pkt(sb_pkt p, bit good); endfunction
  virtual function void token(sb_pkt p, bit addr_hit, bit ep_en); endfunction
  virtual function void host_gap(bit [1:0] speed, longint unsigned gap, bit after_dut, int unsigned mn, int unsigned mx); endfunction
  virtual function void host_ack(bit [1:0] speed, bit [1:0] tt, longint unsigned gap, int unsigned ok, int unsigned stray,
                                 bit is_ack, bit err_tail, bit clean_pkt); endfunction
  virtual function void in_retry(bit [1:0] speed, bit [1:0] tt, bit [3:0] ep); endfunction
  virtual function void txn(sb_exp e, sb_pkt t, sb_allow x, longint unsigned delay, int unsigned tmin, int unsigned tmax,
                            int unsigned maxp, bit tog_out_exp, int unsigned mf_idx); endfunction
  virtual function void iso_out(sb_exp e, int unsigned maxp); endfunction
  virtual function void ignored(int why, bit [1:0] speed); endfunction
  virtual function void sof(sb_pkt p, bit mid); endfunction
  virtual function void reset_ev(bit rx_busy, bit tx_busy, bit pend_tok, bit ack_wait); endfunction
  virtual function void toggle_ev(int ev, bit [1:0] tt, bit [3:0] ep); endfunction
  virtual function void tx_pkt(bit [1:0] speed, int unsigned len, int unsigned stalls, bit underrun, bit aborted); endfunction
  virtual function string rep(); return ""; endfunction
endclass

//------------------------------------------------------------------------------
class usb_pl_sb_core;

  //---------------------------------------------------------------- knobs
  bit          enable_setup_delivery = 1;
  bit          strict_setup_ack  = 1;     // SETUP must be answered with ACK only (8.5.3)
  bit          allow_auto_zlp    = 1;     // DUT may add a ZLP status stage by itself
  int          addr_valid_mode   = 0;     // 0: ignore device_addr_valid, 1: invalid => address 0 only
  bit          check_stimulus    = 1;     // self-check of the PHY stimulus (rx_active tail, sop/eop ...)
  // Timing windows in clocks.  All four tables are filled by set_clock_mhz() from the USB 2.0 bit times
  // (default 60 MHz, UTMI 8-bit); the literals below are the 60 MHz result, index = {LS, FS, HS}.
  real         clk_mhz    = 60.0;
  // Minimum gap between two packets, in clocks from the rx_eop / tx_byte_eop cycle of the first to the rx_sop cycle
  // of the second (7.1.18): host after host (LS/FS 2, HS 88 bit times) and host after a DUT packet (LS/FS 2, HS 8).
  int unsigned ipd_min[3] = '{80, 10, 11};
  int unsigned hr_min[3]  = '{80, 10, 1};
  int unsigned ta_min[3]  = '{80, 10, 1};   // device response window, clocks from rx_eop to tx_byte_sop
  int unsigned ta_max[3]  = '{260, 32, 24}; //   (7.1.18: LS/FS 2 .. 6.5 bit times, HS 8 .. 192 bit times)
  int unsigned ta_tol     = 2;
  int unsigned to_ok[3]   = '{640, 80, 92};     // host packet gap that must still be accepted (7.1.19: 16 bit times LS/FS, 736 HS)
  int unsigned to_stray[3]= '{720, 90, 102};    // gap after which the packet must be ignored (18 bit times LS/FS, 816 HS)
  int unsigned slack      = 120;                // clocks allowed for endpoint-side delivery
  int unsigned mps_in [16];                     // optional per endpoint limits (0 = spec limit)
  int unsigned mps_out[16];
  int unsigned max_msgs   = 20;                 // per rule ID
  bit          verbose    = 0;

  //---------------------------------------------------------------- sampled inputs (set by the caller)
  bit          rst_n;
  bit          rx_active, rx_sop, rx_eop, rx_byte_valid;
  bit [7:0]    rx_byte;
  bit [3:0]    rx_err;                          // {stuff, sync, align, line}
  bit [1:0]    speed;
  bit          tx_valid, tx_ready, tx_sop, tx_eop;
  bit [7:0]    tx_byte;
  bit [1:0]    tt;
  bit          stalled, space, avail, nyet, send_zlp, underrun, dev_addr_valid;
  bit [1:0]    tpf;
  bit [6:0]    dev_addr;
  bit [15:0]   tclr, en;
  bit [7:0]    payload_in;
  bit          payload_in_valid, payload_in_last;
  bit          payload_request, payload_ready, ack_valid;
  bit [3:0]    ep_addr;
  bit [7:0]    pout, sdata;
  bit          pout_last, pout_valid, setup_valid, setup_last;
  bit          x_tx, x_ep;                      // any X/Z on the DUT output groups

  //---------------------------------------------------------------- statistics
  int unsigned n_err, n_warn;
  int unsigned n_chk [string];
  int unsigned n_fail[string];
  int unsigned n_sup [string];
  int unsigned n_host[string];                  // host packet counters by kind
  int unsigned n_dut [string];                  // DUT response counters by kind
  int unsigned n_spd_txn[3];
  int unsigned n_type_txn[4];

  //---------------------------------------------------------------- state
  longint unsigned cyc;
  bit          was_reset = 1;
  int unsigned post_rst;
  // rx assembly
  bit          rx_in_pkt, rx_tail, rx_busy;
  longint unsigned last_end_cyc;      // end (eop cycle) of the previous packet on the bus
  bit          last_src;              // 0 = host, 1 = DUT
  bit          have_last;
  sb_pkt       rx_cur, rx_done;
  // tx assembly
  bit          tx_in_pkt, tx_post, tx_unexpected, tx_stall_prev, tx_sop_eop_single;
  sb_pkt       tx_cur;
  sb_epsnap    tx_snapB;
  bit          tx_underrun_seen;
  int unsigned tx_stall_cnt;
  sb_cov_base  cov;                              // functional coverage collector (null = off)
  bit [7:0]    tx_prev_byte; bit tx_prev_sop, tx_prev_eop;
  // protocol state
  sb_exp       pexp;
  sb_pend      pend;
  sb_ackw      ackw;
  sb_ackw      lastx[16];                       // last IN data per endpoint not yet acknowledged
  bit          tog_out[16], tog_in[16];         // next expected DATA PID (0 = DATA0)
  bit          tog_out_unk[16], tog_in_unk[16];
  int unsigned mf_cnt[16];                      // HS iso transactions seen in this microframe
  bit          sof_seen;
  bit          speed_warned;
  bit [3:0]    last_ctrl_dir_out[16];
  // endpoint stream tracking
  bit          prev_req, prev_ackv, in_active, early_req;
  bit [3:0]    early_ep;
  longint unsigned in_start;
  byte unsigned in_cur[$];
  sb_evt       in_done_q[$];
  sb_evt       exp_out_q[$], obs_out_q[$], exp_set_q[$], obs_set_q[$], exp_ackv_q[$], obs_ackv_q[$];
  byte unsigned out_acc[$], set_acc[$];
  int unsigned forgive_out, forgive_ackv, forgive_set;
  // misc
  int unsigned ctrl_out_last[16];

  // Recompute every timing window for a protocol-layer clock of 'mhz' MHz (USB 2.0 7.1.18, 7.1.19).
  // minimum rounds up, maxima round down (+-0.05 clock for floating point noise).
  function void set_clock_mhz(real mhz);
    real clk_ns, r, bt_ns[3], mn[3], mx[3], ok[3], st[3];
    clk_mhz = mhz;
    clk_ns  = 1000.0 / mhz;
    bt_ns[SB_LS] = 1000.0 / 1.5;   bt_ns[SB_FS] = 1000.0 / 12.0;  bt_ns[SB_HS] = 1000.0 / 480.0;
    mn[SB_LS] = 2;  mn[SB_FS] = 2;  mn[SB_HS] = 8;        // bit times, response minimum
    mx[SB_LS] = 6.5; mx[SB_FS] = 6.5; mx[SB_HS] = 192;    // bit times, response maximum (detachable cable)
    ok[SB_LS] = 16; ok[SB_FS] = 16; ok[SB_HS] = 736;      // host must not time out before
    st[SB_LS] = 18; st[SB_FS] = 18; st[SB_HS] = 816;      // host has timed out by
    for (int i = 0; i < 3; i++) begin
      r = bt_ns[i] / clk_ns;                               // clocks per bit time
      ipd_min[i]  = int'($ceil(((i == SB_HS) ? 88.0 : 2.0) * r - 0.05));
      hr_min[i]   = int'($ceil(((i == SB_HS) ?  8.0 : 2.0) * r - 0.05));
      ta_min[i]   = int'($ceil (mn[i] * r - 0.05));
      ta_max[i]   = int'($floor(mx[i] * r + 0.05));
      to_ok[i]    = int'($floor(ok[i] * r + 0.05));
      to_stray[i] = int'($ceil (st[i] * r - 0.05));
    end
  endfunction

  function new();
    set_clock_mhz(60.0);
    pend = new(); ackw = new();
    foreach (lastx[i]) begin lastx[i] = new(); end
    do_reset();
    was_reset = 1;
  endfunction

  //============================================================== reporting
  virtual function void report(int sev, string id, string msg);
    // sev: 0 error, 1 warning, 2 info.  Overridden by the UVM wrapper.
    $display("[%0t] SB %s %s : %s", $time, (sev == 0) ? "ERROR" : (sev == 1) ? "WARN " : "INFO ", id, msg);
  endfunction

  function void chk(bit ok, string id, string msg);
    n_chk[id] = n_chk.exists(id) ? n_chk[id] + 1 : 1;
    if (!ok) begin
      n_fail[id] = n_fail.exists(id) ? n_fail[id] + 1 : 1;
      if (n_fail[id] <= max_msgs) begin n_err++; report(0, id, $sformatf("[clk %0d] %s", cyc, msg)); end
      else                          n_sup[id] = n_sup.exists(id) ? n_sup[id] + 1 : 1;
    end
  endfunction

  function void warn(bit ok, string id, string msg);
    n_chk[id] = n_chk.exists(id) ? n_chk[id] + 1 : 1;
    if (!ok) begin
      n_fail[id] = n_fail.exists(id) ? n_fail[id] + 1 : 1;
      if (n_fail[id] <= max_msgs) begin n_warn++; report(1, id, $sformatf("[clk %0d] %s", cyc, msg)); end
    end
  endfunction

  function void note(string msg);
    if (verbose) report(2, "SB_NOTE", $sformatf("[clk %0d] %s", cyc, msg));
  endfunction

  function void cnt_host(string k);
    n_host[k] = n_host.exists(k) ? n_host[k] + 1 : 1;
  endfunction

  function void cnt_dut(string k);
    n_dut[k] = n_dut.exists(k) ? n_dut[k] + 1 : 1;
  endfunction

  //============================================================== helpers
  function int spd_idx(bit [1:0] s);
    case (s)
      2'b00:   return SB_LS;
      2'b01:   return SB_FS;
      2'b10:   return SB_HS;
      default: return SB_FS;
    endcase
  endfunction

  function string spd_str(bit [1:0] s);
    case (s) 2'b00: return "LS"; 2'b01: return "FS"; 2'b10: return "HS"; default: return "RSVD"; endcase
  endfunction

  function string tt_str(bit [1:0] t);
    case (t) 0: return "CTRL"; 1: return "ISO"; 2: return "BULK"; default: return "INT"; endcase
  endfunction

  // largest legal data payload (USB 2.0 table 5-? / 9-?), optionally lowered by the test
  function int unsigned max_payload(int sp, int ttv, bit is_in, bit [3:0] ep);
    int unsigned m;
    if (sp == SB_LS)      m = 8;
    else if (sp == SB_FS) m = (ttv == SB_T_ISO) ? 1023 : 64;
    else begin
      case (ttv)
        SB_T_CTRL: m = 64;
        SB_T_BULK: m = 512;
        default:   m = 1024;
      endcase
    end
    if (is_in  && mps_in [ep] != 0 && mps_in [ep] < m) m = mps_in [ep];
    if (!is_in && mps_out[ep] != 0 && mps_out[ep] < m) m = mps_out[ep];
    return m;
  endfunction

  function sb_epsnap cur_snap();
    sb_epsnap s = new();
    s.tt = tt; s.stalled = stalled; s.space = space; s.avail = avail; s.nyet = nyet;
    s.zlp = send_zlp; s.underrun = underrun; s.addr_valid = dev_addr_valid; s.tpf = tpf;
    s.dev_addr = dev_addr; s.en = en;
    return s;
  endfunction

  function bit [15:0] pid_mask(bit [3:0] p);
    bit [15:0] m = '0;
    m[p] = 1'b1;
    return m;
  endfunction

  function bit [15:0] in_tog_mask(bit [3:0] ep);
    if (tog_in_unk[ep]) return pid_mask(SB_PID_DATA0) | pid_mask(SB_PID_DATA1);
    return tog_in[ep] ? pid_mask(SB_PID_DATA1) : pid_mask(SB_PID_DATA0);
  endfunction

  // 0 = mismatch, 1 = match, 2 = unknown
  function int match_state(sb_exp e);
    if (!(e.dpid == SB_PID_DATA0 || e.dpid == SB_PID_DATA1)) return 2;
    if (tog_out_unk[e.ep]) return 2;
    return ((e.dpid == SB_PID_DATA1) == tog_out[e.ep]) ? 1 : 0;
  endfunction

  //============================================================== reset
  function void do_reset();
    if (cov != null) cov.reset_ev(rx_in_pkt, tx_in_pkt, pend.valid, ackw.valid);
    rx_in_pkt = 0; rx_tail = 0; rx_busy = 0; rx_cur = null; rx_done = null; have_last = 0;
    tx_in_pkt = 0; tx_post = 0; tx_stall_prev = 0; tx_cur = null;
    pexp = null; pend.valid = 0; ackw.valid = 0;
    for (int i = 0; i < 16; i++) begin
      lastx[i].valid = 0; tog_out[i] = 0; tog_in[i] = 0; tog_out_unk[i] = 0; tog_in_unk[i] = 0; mf_cnt[i] = 0;
      ctrl_out_last[i] = 0;
    end
    sof_seen = 0; prev_req = 0; prev_ackv = 0; in_active = 0; early_req = 0; in_cur.delete(); in_done_q.delete();
    exp_out_q.delete(); obs_out_q.delete(); exp_set_q.delete(); obs_set_q.delete();
    exp_ackv_q.delete(); obs_ackv_q.delete(); out_acc.delete(); set_acc.delete();
    forgive_out = 0; forgive_ackv = 0; forgive_set = 0;
    was_reset = 1; post_rst = 0;
  endfunction

  //============================================================== per clock
  function void step();
    cyc++;
    if (!rst_n) begin
      if (!was_reset) do_reset();
      chk(!tx_valid, "SB_RST_TX", "tx_byte_valid must be low while rst_n is low");
      return;
    end
    was_reset = 0;
    post_rst++;
    if (!speed_warned && speed == 2'b11) begin
      speed_warned = 1;
      chk(0, "SB_SPEED", "speed = 2'b11 is reserved");
    end
    x_checks();
    toggle_clear();
    rx_step();
    tx_step();
    ep_step();
    timers();
    reconcile(0);
  endfunction

  function void x_checks();
    if (post_rst > 2) begin
      chk(!x_tx, "SB_X_TX", "X/Z on tx_byte_valid/sop/eop/tx_byte after reset");
      chk(!x_ep, "SB_X_EP", "X/Z on payload_request/payload_ready/ack/setup_valid/payload_out_valid after reset");
    end
  endfunction

  function void toggle_clear();
    for (int i = 0; i < 16; i++) begin
      if (tclr[i]) begin
        tog_in[i] = 0; tog_out[i] = 0; tog_in_unk[i] = 0; tog_out_unk[i] = 0;
        lastx[i].valid = 0; mf_cnt[i] = 0;
        if (ackw.valid && ackw.ep == i) ackw.valid = 0;
        if (cov != null) cov.toggle_ev(T_CLR, tt, i);
        note($sformatf("endpoint_toggle_clr[%0d]", i));
      end
    end
  endfunction

  //============================================================== host (PHY rx) side
  function void rx_step();
    bit tail_now;
    tail_now = 0;
    rx_busy  = rx_in_pkt;                        // packet active in this clock (up to and including rx_eop)

    // ---- tail clock of the previous packet --------------------------------
    if (rx_tail) begin
      rx_tail = 0; tail_now = 1;
      if (check_stimulus)
        chk(rx_active, "SB_STIM_TAIL", "rx_active must stay high one more clock after the rx_eop cycle");
      if (rx_active && rx_err != 0) rx_done.err_tail = 1;
      dispatch(rx_done);
      rx_done = null;
      if (early_req) begin early_req = 0; check_req(early_ep); end
    end
    if (tail_now && check_stimulus) begin
      chk(!rx_sop, "SB_STIM_SOP", "rx_sop asserted in the extra rx_active clock after the previous rx_eop");
      chk(!rx_byte_valid, "SB_STIM_BYTE", "rx_byte_valid asserted in the extra rx_active clock after rx_eop");
    end

    // ---- packet ended without rx_eop ----------------------------------------
    if (rx_in_pkt && !rx_active) begin
      rx_cur.aborted = 1; rx_cur.eop_cyc = cyc - 1; rx_cur.snap = cur_snap();
      rx_in_pkt = 0;
      note("host packet aborted (rx_active dropped without rx_eop)");
      dispatch(rx_cur);
      rx_cur = null;
    end

    // ---- start of a packet --------------------------------------------------
    if (rx_active && !tail_now) begin
      if (rx_sop) begin
        if (rx_in_pkt) begin
          if (check_stimulus) chk(0, "SB_STIM_SOP", "rx_sop inside a packet");
          rx_cur.aborted = 1; rx_cur.eop_cyc = cyc - 1; rx_cur.snap = cur_snap();
          dispatch(rx_cur);
        end
        start_rx(0);
      end
      else if (!rx_in_pkt && rx_byte_valid) begin
        if (check_stimulus) chk(0, "SB_STIM_SOP", "rx_byte_valid without rx_sop at the start of a packet");
        start_rx(1);
      end
    end
    else if (rx_active && tail_now && rx_sop) begin
      start_rx(0);                               // the stimulus error was already reported
    end

    // ---- body ---------------------------------------------------------------
    if (rx_in_pkt) begin
      if (rx_err != 0) rx_cur.errs |= rx_err;
      if (rx_byte_valid) rx_cur.b.push_back(rx_byte);
      if (rx_eop) begin
        rx_cur.eop_cyc = cyc; rx_cur.snap = cur_snap();
        last_end_cyc = cyc; last_src = 0; have_last = 1;
        rx_in_pkt = 0; rx_tail = 1; rx_done = rx_cur; rx_cur = null;
      end
    end
    else begin
      if (check_stimulus) begin
        chk(!rx_eop, "SB_STIM_EOP", "rx_eop without a packet");
        chk(!(rx_byte_valid && !rx_active), "SB_STIM_IDLE", "rx_byte_valid while rx_active is low");
      end
    end
  endfunction

  function void start_rx(bit nosop);
    rx_cur = new();
    rx_cur.sop_cyc = cyc; rx_cur.speed = speed; rx_cur.nosop = nosop; rx_cur.errs = '0;
    rx_in_pkt = 1;
    // stimulus rule: gap to the previous packet (host after host, host after a DUT packet), USB 2.0 7.1.18
    if (cov != null && have_last)
      cov.host_gap(speed, cyc - last_end_cyc, last_src, last_src ? hr_min[spd_idx(speed)] : ipd_min[spd_idx(speed)], to_stray[spd_idx(speed)]);
    if (check_stimulus && have_last) begin
      longint unsigned gap = cyc - last_end_cyc;
      int unsigned     mn  = last_src ? hr_min[spd_idx(speed)] : ipd_min[spd_idx(speed)];
      chk(gap >= mn, "SB_STIM_GAP", $sformatf("host packet %0d clocks after the end of the previous %s packet; minimum is %0d (USB 2.0 7.1.18)",
                                              gap, last_src ? "DUT" : "host", mn));
    end
    // a new host packet while the DUT still owes an answer: either the window is over or the host gave up
    if (pexp != null && pexp.kind != PE_SILENT && !pexp.done && !pexp.started) begin
      if (cyc - pexp.ref_cyc > ta_max[spd_idx(pexp.speed)] + ta_tol) eval_no_response(pexp);
      else begin pexp.done = 1; note("host started a new packet before the response window ended; transaction not checked"); end
    end
  endfunction

  //------------------------------------------------------------ host packet dispatch
  function void set_silent(string why, bit [3:0] ep = 0, bit [1:0] sp = 2'b01);
    pexp = new();
    pexp.kind = PE_SILENT; pexp.why = why; pexp.ep = ep; pexp.speed = sp; pexp.ref_cyc = cyc;
  endfunction

  function bit addr_hit(sb_pkt p);
    if (addr_valid_mode == 1 && !p.snap.addr_valid) return (p.addr == 0);
    return (p.addr == p.snap.dev_addr);
  endfunction

  function void dispatch(sb_pkt p);
    bit good, token_like, data_like;
    int sp;
    p.decode();
    sp = spd_idx(p.speed);
    good = p.pid_ok && p.shape_ok && p.crc_ok && p.clean();
    cnt_host(p.cls == SB_C_BAD ? "BAD" : sb_pid_name(p.pid));
    if (cov != null) cov.host_pkt(p, good);
    if (verbose) note({"HOST ", p.str(), good ? "" : "  (invalid)"});

    // ---- 1. host answer to the IN data that the DUT has sent -------------------
    if (ackw.valid) begin
      longint unsigned gap = p.sop_cyc - ackw.end_cyc;
      bit is_ack = p.pid_ok && p.cls == SB_C_HS && p.pid == SB_PID_ACK && p.shape_ok;
      sb_evt ev;
      if (cov != null && is_ack) cov.host_ack(p.speed, p.snap.tt, gap, to_ok[sp], to_stray[sp], is_ack, p.err_tail, p.clean());
      if (is_ack && p.clean() && !p.err_tail && gap < to_stray[sp]) begin
        if (gap <= to_ok[sp]) begin
          ev = new(); ev.ep = ackw.ep; ev.cyc = p.eop_cyc;
          exp_ackv_q.push_back(ev);
        end
        else forgive_ackv++;
        // data toggle moves only after a good ACK (8.6.2)
        tog_in[ackw.ep] = ~(ackw.pid == SB_PID_DATA1);
        tog_in_unk[ackw.ep] = 0;
        if (cov != null) cov.toggle_ev(T_IN_FLIP, p.snap.tt, ackw.ep);
        lastx[ackw.ep].valid = 0;
        ackw.valid = 0;
        set_silent("host ACK needs no answer");
        return;
      end
      if (is_ack && p.err_tail) begin tog_in_unk[ackw.ep] = 1; forgive_ackv++; ackw.valid = 0; set_silent("ambiguous ACK"); return; end
      if (cov != null) cov.in_retry(p.speed, p.snap.tt, ackw.ep);
      ackw.valid = 0;                            // not acknowledged: toggle and data stay, retry expected
    end

    token_like = p.pid_ok && (p.cls == SB_C_TOKEN || p.cls == SB_C_SOF || p.cls == SB_C_PING);
    data_like  = !p.pid_ok || p.cls == SB_C_DATA || p.cls == SB_C_BAD;

    if (token_like) begin
      bit pend_was = pend.valid;
      pend.valid = 0;
      if (cov != null && good && p.pid != SB_PID_SOF) cov.token(p, addr_hit(p), p.snap.en[p.ep]);
      if (!good) begin
        if (cov != null) cov.ignored(IG_BAD_TOKEN, p.speed);
        set_silent("token with bad CRC5 / length / PHY error is ignored (8.3.5)");
        cnt_host("TOKEN_BAD");
      end
      else if (p.pid == SB_PID_SOF)   begin on_sof(p); if (cov != null) cov.sof(p, pend_was); end
      else if (p.pid == SB_PID_IN)    on_tok_in(p);
      else if (p.pid == SB_PID_PING)  on_tok_ping(p);
      else                            on_tok_out_setup(p);
    end
    else if (data_like) begin
      on_data(p, good);
    end
    else begin
      pend.valid = 0;
      set_silent("host handshake / special packet needs no answer");
    end
  endfunction

  function void on_sof(sb_pkt p);
    sof_seen = 1;
    for (int i = 0; i < 16; i++) mf_cnt[i] = 0;
    set_silent("SOF is never answered (8.4.3)");
  endfunction

  function void on_tok_in(sb_pkt p);
    if (!addr_hit(p) || !p.snap.en[p.ep]) begin
      if (cov != null) cov.ignored(!addr_hit(p) ? IG_ADDR : IG_DISABLED, p.speed);
      set_silent("IN token for another address / disabled endpoint is ignored", p.ep, p.speed);
      return;
    end
    pexp = new();
    pexp.kind = PE_IN; pexp.ref_cyc = p.eop_cyc; pexp.ep = p.ep; pexp.speed = p.speed; pexp.a = p.snap;
    n_spd_txn[spd_idx(p.speed)]++; n_type_txn[p.snap.tt]++;
  endfunction

  function void on_tok_ping(sb_pkt p);
    if (!addr_hit(p) || !p.snap.en[p.ep]) begin
      if (cov != null) cov.ignored(!addr_hit(p) ? IG_ADDR : IG_DISABLED, p.speed);
      set_silent("PING token for another address / disabled endpoint is ignored", p.ep, p.speed);
      return;
    end
    if (spd_idx(p.speed) != SB_HS) begin
      if (cov != null) cov.ignored(IG_PING_NOT_HS, p.speed);
      set_silent("PING exists only at high speed (8.5.1)", p.ep, p.speed);
      return;
    end
    pexp = new();
    pexp.kind = PE_PING; pexp.ref_cyc = p.eop_cyc; pexp.ep = p.ep; pexp.speed = p.speed; pexp.a = p.snap;
  endfunction

  function void on_tok_out_setup(sb_pkt p);
    pend.valid = 1; pend.pid = p.pid; pend.ep = p.ep; pend.eop_cyc = p.eop_cyc; pend.snap = p.snap;
    pend.ignored = !(addr_hit(p) && p.snap.en[p.ep]);
    if (cov != null && pend.ignored) cov.ignored(!addr_hit(p) ? IG_ADDR : IG_DISABLED, p.speed);
    set_silent("a token alone is not answered", p.ep, p.speed);
    if (pend.ignored) note("OUT/SETUP token for another address / disabled endpoint, following DATA must be ignored");
  endfunction

  function void on_data(sb_pkt p, bit good);
    longint unsigned gap;
    int sp = spd_idx(p.speed);
    bit data_ok, ambig;
    sb_exp e;
    if (!pend.valid) begin
      if (cov != null) cov.ignored(IG_DATA_NO_TOKEN, p.speed);
      set_silent("DATA packet without a preceding OUT/SETUP token is ignored", 0, p.speed);
      return;
    end
    gap = p.sop_cyc - pend.eop_cyc;
    pend.valid = 0;
    if (gap >= to_stray[sp]) begin
      if (cov != null) cov.ignored(IG_DATA_LATE, p.speed);
      set_silent("DATA packet arrived after the inter-packet timeout, transaction is dead", pend.ep, p.speed);
      return;
    end
    if (pend.ignored) begin
      if (cov != null) cov.ignored(IG_DATA_OTHER, p.speed);
      set_silent("DATA after a token for another device / endpoint is ignored", pend.ep, p.speed);
      return;
    end
    ambig   = (gap > to_ok[sp]) || p.err_tail;
    data_ok = good && p.cls == SB_C_DATA;
    if (data_ok && (p.pid == SB_PID_DATA2 || p.pid == SB_PID_MDATA) && sp != SB_HS) data_ok = 0;
    if (!data_ok) begin
      if (cov != null) cov.ignored(IG_DATA_BAD, p.speed);
      set_silent("corrupted / invalid DATA packet is ignored, no handshake (8.5.3, 8.6.4)", pend.ep, p.speed);
      return;
    end
    e = new();
    e.kind = (pend.pid == SB_PID_SETUP) ? PE_SETUP : PE_OUT;
    e.ref_cyc = p.eop_cyc; e.ep = pend.ep; e.speed = p.speed; e.a = p.snap;
    e.dpid = p.pid; e.pay = p.pay; e.ambig = ambig;
    e.oversize = (p.pay.size() > max_payload(sp, p.snap.tt, 0, pend.ep));
    n_spd_txn[sp]++; n_type_txn[p.snap.tt]++;

    // isochronous OUT: never a handshake, the data is simply consumed (8.5.? / 5.6)
    if (e.kind == PE_OUT && p.snap.tt == SB_T_ISO) begin
      pexp = e; pexp.kind = PE_SILENT; pexp.why = "isochronous OUT has no handshake (8.4.? / 5.6.3)";
      if (cov != null) cov.iso_out(e, max_payload(sp, p.snap.tt, 0, e.ep));
      if (!e.oversize) deliver_out(e, p.snap.space ? 0 : 1);
      return;
    end
    pexp = e;
  endfunction

  //------------------------------------------------------------ delivery expectations
  function void deliver_out(sb_exp e, bit unsure);
    sb_evt ev;
    if (e.pay.size() == 0) return;                   // ZLP: nothing is forwarded
    if (unsure) begin forgive_out++; return; end
    ev = new(); ev.ep = e.ep; ev.d = e.pay; ev.cyc = cyc;
    exp_out_q.push_back(ev);
  endfunction

  function void deliver_setup(sb_exp e);
    sb_evt ev = new();
    ev.ep = e.ep; ev.d = e.pay; ev.cyc = cyc;
    exp_set_q.push_back(ev);
  endfunction

  //============================================================== DUT (PHY tx) side
  function void tx_step();
    bit xfer;
    xfer = tx_valid && tx_ready;

    // ---- interface protocol: stable while waiting for ready -------------------
    if (tx_stall_prev)
      chk(tx_valid && tx_byte == tx_prev_byte && tx_sop == tx_prev_sop && tx_eop == tx_prev_eop,
          "SB_TX_STABLE", "tx_byte/sop/eop/valid changed while tx_byte_ready was low");
    tx_stall_prev = tx_valid && !tx_ready;
    if (tx_in_pkt && tx_valid && !tx_ready) tx_stall_cnt++;
    tx_prev_byte = tx_byte; tx_prev_sop = tx_sop; tx_prev_eop = tx_eop;

    // ---- half duplex ------------------------------------------------------------
    chk(!(tx_valid && rx_busy), "SB_TX_COLLISION", "DUT drives tx_byte_valid while the host packet is still active");

    // ---- underrun flag (HS: the packet must be corrupted; LS/FS: not checked) ------
    if (tx_in_pkt) begin
      if (underrun) tx_underrun_seen = 1;
    end
    else if (tx_post) begin
      tx_post = 0;
    end

    // ---- packet gap: valid must not drop inside a packet ---------------------------
    if (tx_in_pkt && !tx_valid) begin
      chk(tx_underrun_seen, "SB_TX_GAP", "tx_byte_valid dropped inside a packet before tx_byte_eop");
      finish_tx(1);
    end

    if (xfer) begin
      if (tx_sop) begin
        if (tx_in_pkt) begin chk(0, "SB_TX_SOP", "tx_byte_sop inside a packet"); finish_tx(1); end
        start_tx();
      end
      else chk(tx_in_pkt, "SB_TX_SOP", "tx_byte_valid without tx_byte_sop at the start of a packet");
      if (tx_in_pkt) begin
        tx_cur.b.push_back(tx_byte);
        if (tx_eop) begin tx_sop_eop_single = tx_sop; finish_tx(0); end
      end
      else if (tx_eop) chk(0, "SB_TX_EOP", "tx_byte_eop outside a packet");
    end
    else if (tx_valid && !tx_ready && tx_sop && !tx_in_pkt) begin
      // first byte presented, PHY not ready yet: the response has started
    end
  endfunction

  function void start_tx();
    int sp = spd_idx(speed);
    longint unsigned d;
    tx_in_pkt = 1; tx_cur = new(); tx_cur.sop_cyc = cyc; tx_cur.speed = speed; tx_stall_cnt = 0;
    tx_snapB = cur_snap(); tx_underrun_seen = underrun; tx_unexpected = 0;
    if (pexp == null || pexp.kind == PE_SILENT || pexp.done) begin
      tx_unexpected = 1;
      chk(0, "SB_RESP_UNEXPECTED",
          $sformatf("DUT transmitted a packet but no response was due (%s)",
                    (pexp == null) ? "no host packet yet" : (pexp.done ? "transaction already answered" : pexp.why)));
      return;
    end
    pexp.started = 1;
    d = cyc - pexp.ref_cyc;
    chk(d + ta_tol >= ta_min[sp], "SB_RESP_EARLY",
        $sformatf("response started %0d clk after the host rx_eop; minimum is %0d (%s)", d, ta_min[sp], spd_str(speed)));
    chk(d <= ta_max[sp] + ta_tol, "SB_RESP_LATE",
        $sformatf("response started %0d clk after the host rx_eop; maximum is %0d (%s)", d, ta_max[sp], spd_str(speed)));
  endfunction

  function void finish_tx(bit aborted);
    sb_exp e = pexp;
    tx_in_pkt = 0; tx_post = 1;
    if (tx_cur == null) return;
    tx_cur.eop_cyc = cyc; tx_cur.aborted = aborted;
    last_end_cyc = cyc; last_src = 1; have_last = 1;
    tx_cur.decode();
    cnt_dut(tx_cur.cls == SB_C_BAD ? "BAD" : sb_pid_name(tx_cur.pid));
    if (cov != null) cov.tx_pkt(tx_cur.speed, tx_cur.b.size(), tx_stall_cnt, tx_underrun_seen, aborted);
    if (verbose) note({"DUT  ", tx_cur.str()});
    if (!tx_unexpected && e != null) begin
      if (aborted) e.done = 1;
      else         eval_response(e, tx_cur);
    end
    else if (tx_unexpected && !aborted) begin
      // still validate the packet format
      chk(tx_cur.pid_ok, "SB_TX_PID", "PID check field of the transmitted packet is wrong");
    end
    tx_cur = null;
  endfunction

  //============================================================== expectation builder
  function sb_allow build_allow(sb_exp e, sb_epsnap s);
    sb_allow x = new();
    int sp   = spd_idx(e.speed);
    int ttv  = s.tt;
    bit hs   = (sp == SB_HS);
    bit hsno = hs && (ttv == SB_T_CTRL || ttv == SB_T_BULK);   // NYET / PING capable endpoint
    int ms;
    x.dpids = '0; x.zlp_only = 0; x.nonzlp_only = 0;
    // ---- combinations outside the specification (LS bulk / iso): only a sanity check ----
    if (sp == SB_LS && (ttv == SB_T_BULK || ttv == SB_T_ISO)) begin
      x.relaxed = 1; x.none = 1; x.ack = 1; x.nak = 1; x.stall = 1; x.data = 1; x.dpids = 16'hFFFF;
      x.why = "(low speed supports only control and interrupt)";
      return x;
    end
    case (e.kind)
      //------------------------------------------------------------------ IN
      PE_IN: begin
        x.why = "(IN)";
        if (ttv == SB_T_ISO) begin
          x.data = 1; x.payload_chk = s.avail && !s.zlp; x.none = !s.avail && !s.zlp ? 1 : 0;
          x.dpids = iso_in_pids(e.ep, hs, s.tpf);
          x.corrupt_ok = s.underrun;
          if (s.zlp) x.zlp_only = 1;
          x.why = "(isochronous IN: data or nothing, never a handshake)";
        end
        else if (s.stalled) begin
          x.stall = 1; x.why = "(endpoint halted -> STALL, 8.5.3.4)";
        end
        else if (s.zlp && ttv == SB_T_CTRL) begin      // send_zlp is a control-endpoint input: ignored on interrupt/bulk
          x.data = 1; x.zlp_only = 1; x.dpids = in_tog_mask(e.ep); x.why = "(send_zlp -> zero length DATA)";
        end
        else if (s.avail) begin
          x.data = 1; x.nonzlp_only = 1; x.payload_chk = 1; x.dpids = in_tog_mask(e.ep);
          x.corrupt_ok = s.underrun; x.why = "(data available -> DATA with the endpoint payload)";
        end
        else begin
          x.nak = 1; x.why = "(no data -> NAK, 8.5.3.4)";
          if (allow_auto_zlp && ttv == SB_T_CTRL && ctrl_out_last[e.ep] != 0) begin
            x.data = 1; x.zlp_only = 1; x.dpids = in_tog_mask(e.ep); x.why = "(no data -> NAK, or DUT status ZLP)";
          end
        end
        // HS high-bandwidth interrupt (5.9.1) uses the normal DATA0/DATA1 toggle for every transaction of a microframe:
        // DATA2 and MDATA are isochronous PIDs and are not accepted on an interrupt endpoint.
      end
      //------------------------------------------------------------------ OUT
      PE_OUT: begin
        x.why = "(OUT)";
        if (ttv == SB_T_ISO) begin x.none = 1; x.why = "(isochronous OUT: no handshake)"; return x; end
        if (e.oversize) begin x.none = 1; x.nak = 1; x.stall = 1; x.why = "(oversize packet must not be ACKed)"; end
        else if (s.stalled) begin x.stall = 1; x.why = "(endpoint halted -> STALL)"; end
        else begin
          ms = match_state(e);
          if (!s.space) begin
            x.nak = 1; x.why = "(no space -> NAK)";
            if (ms != 1) begin x.ack = 1; if (hsno) x.nyet = 1; end
          end
          else begin
            if (ms != 0) begin
              if (hsno && s.nyet) x.nyet = 1; else x.ack = 1;
            end
            if (ms != 1) begin x.ack = 1; if (hsno) x.nyet = 1; end   // sequence mismatch: ACK and discard (8.6.4)
            x.why = (ms == 0) ? "(toggle mismatch -> ACK, data discarded)" :
                    (s.nyet && hsno) ? "(HS, endpoint_nyet -> NYET)" : "(OUT accepted -> ACK)";
          end
        end
        if (e.ambig) x.none = 1;
      end
      //------------------------------------------------------------------ SETUP
      PE_SETUP: begin
        x.why = "(SETUP)";
        if (ttv != SB_T_CTRL) begin
          x.none = 1; x.ack = 1; x.nak = 1; x.stall = 1; x.why = "(SETUP to a non-control endpoint: undefined)";
        end
        else if (e.dpid != SB_PID_DATA0 || e.pay.size() != 8) begin
          x.none = 1; x.why = "(SETUP data must be DATA0 with 8 bytes, otherwise ignored)";
        end
        else begin
          x.ack = 1; x.why = "(SETUP is always ACKed, 8.5.3)";
          if (!strict_setup_ack) begin x.nak = 1; x.stall = 1; end
        end
        if (e.ambig) x.none = 1;
      end
      //------------------------------------------------------------------ PING
      PE_PING: begin
        x.why = "(PING)";
        if (ttv != SB_T_CTRL && ttv != SB_T_BULK) begin x.none = 1; x.why = "(PING only for bulk / control OUT)"; end
        else if (s.stalled) x.stall = 1;
        else if (s.space)   x.ack   = 1;
        else                x.nak   = 1;
      end
      default: x.none = 1;
    endcase
    return x;
  endfunction

  // data PIDs of a high speed isochronous IN (5.9.2): 1 txn DATA0; 2 txn DATA1,DATA0; 3 txn DATA2,DATA1,DATA0
  function bit [15:0] iso_in_pids(bit [3:0] ep, bit hs, bit [1:0] tpf);
    if (!hs || tpf == 0) return pid_mask(SB_PID_DATA0);
    if (!sof_seen) return pid_mask(SB_PID_DATA0) | pid_mask(SB_PID_DATA1) | pid_mask(SB_PID_DATA2);
    if (tpf == 1) return (mf_cnt[ep] == 0) ? pid_mask(SB_PID_DATA1) : pid_mask(SB_PID_DATA0);
    case (mf_cnt[ep])
      0:       return pid_mask(SB_PID_DATA2);
      1:       return pid_mask(SB_PID_DATA1);
      default: return pid_mask(SB_PID_DATA0);
    endcase
  endfunction

  //============================================================== response evaluation
  function void eval_no_response(sb_exp e);
    sb_allow x = build_allow(e, e.a);
    sb_epsnap n = cur_snap();
    if (e.a.differs(n)) x.merge(build_allow(e, n));
    chk(x.none, "SB_RESP_MISSING",
        $sformatf("no response from the DUT within %0d clk after the host packet; expected %s",
                  ta_max[spd_idx(e.speed)], x.str()));
    e.done = 1;
  endfunction

  function void eval_response(sb_exp e, sb_pkt t);
    sb_allow x = build_allow(e, e.a);
    int sp = spd_idx(e.speed);
    bit hs = (sp == SB_HS);
    bit ok;
    string kind;
    int ms;
    if (e.a.differs(tx_snapB)) x.merge(build_allow(e, tx_snapB));
    e.done = 1;

    if (!t.pid_ok) begin chk(0, "SB_TX_PID", $sformatf("PID check field wrong in DUT packet %s", t.str())); return; end
    chk(t.shape_ok, "SB_TX_SHAPE", $sformatf("DUT packet has an illegal length for its PID: %s", t.str()));
    if (cov != null && t.shape_ok)
      cov.txn(e, t, x, t.sop_cyc - e.ref_cyc, ta_min[sp], ta_max[sp], max_payload(sp, e.a.tt, e.kind == PE_IN, e.ep),
              tog_out[e.ep], mf_cnt[e.ep]);

    case (t.cls)
      SB_C_HS: begin
        ok = 0; kind = sb_pid_name(t.pid);
        case (t.pid)
          SB_PID_ACK:   ok = x.ack;
          SB_PID_NAK:   ok = x.nak;
          SB_PID_STALL: ok = x.stall;
          SB_PID_NYET:  ok = x.nyet;
          default: ;
        endcase
        chk(t.pid != SB_PID_NYET || hs, "SB_HS_ONLY", "NYET is a high-speed only handshake (8.5.1)");
        chk(t.cls == SB_C_HS && t.b.size() == 1 && tx_sop_eop_single, "SB_TX_HS_FRAME",
            "a handshake must be one byte carrying both tx_byte_sop and tx_byte_eop");
        chk(ok, "SB_RESP_KIND",
            $sformatf("DUT answered %s but the legal answers are %s  [ep%0d %s %s]",
                      kind, x.str(), e.ep, spd_str(e.speed), tt_str(e.a.tt)));
        apply_handshake(e, t, ok);
      end
      SB_C_DATA: begin
        kind = sb_pid_name(t.pid);
        if (!t.shape_ok) return;
        chk(x.data, "SB_RESP_KIND",
            $sformatf("DUT answered %s but the legal answers are %s  [ep%0d %s %s]",
                      kind, x.str(), e.ep, spd_str(e.speed), tt_str(e.a.tt)));
        chk(e.kind == PE_IN, "SB_DATA_DIR", "DUT sent a DATA packet that is not an answer to an IN token");
        if (x.data && e.kind == PE_IN) check_in_data(e, t, x);
      end
      default: begin
        chk(0, "SB_TX_PID", $sformatf("DUT transmitted a packet type a device never sends: %s", t.str()));
      end
    endcase
  endfunction

  //------------------------------------------------------------ handshake side effects
  function void apply_handshake(sb_exp e, sb_pkt t, bit legal);
    int ms;
    if (!legal) return;
    case (e.kind)
      PE_SETUP: if (t.pid == SB_PID_ACK) begin
        if (cov != null) cov.toggle_ev(T_SETUP_RST, e.a.tt, e.ep);
        tog_out[e.ep] = 1; tog_in[e.ep] = 1; tog_out_unk[e.ep] = 0; tog_in_unk[e.ep] = 0;
        lastx[e.ep].valid = 0; ctrl_out_last[e.ep] = 1;
        if (e.a.tt == SB_T_CTRL && enable_setup_delivery) deliver_setup(e);
        else if (enable_setup_delivery) forgive_set++;
      end
      PE_OUT: if (t.pid == SB_PID_ACK || t.pid == SB_PID_NYET) begin
        ms = match_state(e);
        if (e.dpid == SB_PID_DATA0 || e.dpid == SB_PID_DATA1) begin
          if (cov != null && ((e.dpid == SB_PID_DATA1) == tog_out[e.ep])) cov.toggle_ev(T_OUT_FLIP, e.a.tt, e.ep);
          tog_out[e.ep] = (e.dpid == SB_PID_DATA0);     // next expected PID is the opposite of the one just ACKed
          tog_out_unk[e.ep] = 0;
        end
        if (e.a.tt == SB_T_CTRL) ctrl_out_last[e.ep] = 1;
        if (ms == 1)      deliver_out(e, 0);
        else if (ms == 2) deliver_out(e, 1);
      end
      default: ;
    endcase
  endfunction

  //------------------------------------------------------------ IN data checks
  function void check_in_data(sb_exp e, sb_pkt t, sb_allow x);
    int sp = spd_idx(e.speed);
    int ttv = e.a.tt;
    int unsigned maxp = max_payload(sp, ttv, 1, e.ep);
    bit crc_bad = !t.crc_ok;
    bit corrupt = x.corrupt_ok || tx_underrun_seen;
    sb_evt ev;
    bit have_stream;
    string c = $sformatf("[ep%0d %s %s]", e.ep, spd_str(e.speed), tt_str(e.a.tt));

    chk(x.dpids[t.pid], "SB_DATA_PID",
        $sformatf("DATA PID %s is wrong, expected one of %s %s (toggle / sequence rule 8.6)", sb_pid_name(t.pid), x.str(), c));
    chk(t.pid != SB_PID_MDATA, "SB_DATA_PID", "a device never sends MDATA");
    chk(t.pid == SB_PID_DATA0 || t.pid == SB_PID_DATA1 || sp == SB_HS, "SB_HS_ONLY", "DATA2 is a high-speed only PID");
    chk(t.pay.size() <= maxp, "SB_DATA_LEN",
        $sformatf("DATA payload %0d bytes exceeds the maximum packet size %0d %s", t.pay.size(), maxp, c));
    if (x.zlp_only)    chk(t.pay.size() == 0, "SB_DATA_ZLP", $sformatf("send_zlp is set, DATA must be zero length, got %0d bytes %s", t.pay.size(), c));
    if (x.nonzlp_only) chk(t.pay.size() != 0, "SB_DATA_ZLP", $sformatf("endpoint has data, DATA must not be zero length %s", c));

    // ---- CRC16 / underrun --------------------------------------------------------------
    if (tx_underrun_seen) begin
      if (sp == SB_HS) chk(crc_bad, "SB_UNDERRUN", {"endpoint_underrun: the HS packet must be corrupted (bad CRC16) ", c});
      // LS/FS underrun is not checked (no force_bitstuff_err output on the DUT)
    end
    else begin
      chk(!crc_bad, "SB_DATA_CRC16", $sformatf("CRC16 wrong: received %02h%02h, expected %04h %s",
            t.b[t.b.size()-1], t.b[t.b.size()-2], sb_crc16(t.b, 1, t.b.size() - 3), c));
    end

    // ---- payload against the endpoint stream ----------------------------------------------
    have_stream = 0;
    while (in_done_q.size() > 0 && !have_stream) begin
      if (in_done_q[0].cyc >= e.ref_cyc) begin ev = in_done_q[0]; have_stream = 1; end
      in_done_q.pop_front();
    end
    if (t.pay.size() > 0) begin
      if (have_stream) begin
        chk(compare_bytes(t.pay, ev.d), "SB_DATA_PAYLOAD",
            $sformatf("DATA payload differs from the bytes the endpoint supplied on payload_in %s\n    wire: %s\n    ep  : %s",
                      c, bytes_str(t.pay), bytes_str(ev.d)));
      end
      else if (lastx[e.ep].valid) begin
        chk(compare_bytes(t.pay, lastx[e.ep].pay), "SB_RETRY",
            $sformatf("retransmitted DATA differs from the packet that was not ACKed %s", c));
      end
      else if (ttv != SB_T_ISO) begin
        chk(0, "SB_DATA_PAYLOAD", {"DATA payload sent without any payload_request / payload_in stream from the endpoint ", c});
      end
    end
    else if (have_stream) chk(ev.d.size() == 0, "SB_DATA_PAYLOAD", {"endpoint supplied bytes but DUT sent a zero length packet ", c});

    if (lastx[e.ep].valid && have_stream && ttv != SB_T_ISO)
      chk(compare_bytes(ev.d, lastx[e.ep].pay), "SB_RETRY",
          $sformatf("endpoint supplied different bytes for the retry of an un-ACKed packet %s", c));

    // ---- retry rule (8.6.2): same PID and same data until the host ACKs ------------------------
    if (lastx[e.ep].valid && ttv != SB_T_ISO && !tog_in_unk[e.ep])
      chk(t.pid == lastx[e.ep].pid, "SB_RETRY",
          $sformatf("retry after a missing ACK must use the same PID: before %s now %s %s",
                    sb_pid_name(lastx[e.ep].pid), sb_pid_name(t.pid), c));

    // ---- state -----------------------------------------------------------------------------
    if (ttv == SB_T_ISO) begin
      mf_cnt[e.ep]++;
    end
    else begin
      if (t.pid == SB_PID_DATA0 || t.pid == SB_PID_DATA1) begin
        tog_in[e.ep] = (t.pid == SB_PID_DATA1); tog_in_unk[e.ep] = 0;     // resync to what was actually sent
      end
      if (!crc_bad && !tx_underrun_seen) begin
        ackw.valid = 1; ackw.ep = e.ep; ackw.pid = t.pid; ackw.pay = t.pay; ackw.end_cyc = t.eop_cyc;
        lastx[e.ep].valid = 1; lastx[e.ep].ep = e.ep; lastx[e.ep].pid = t.pid; lastx[e.ep].pay = t.pay;
      end
    end
    ctrl_out_last[e.ep] = 0;
  endfunction

  function bit compare_bytes(byte unsigned a[$], byte unsigned b[$]);
    if (a.size() != b.size()) return 0;
    foreach (a[i]) if (a[i] !== b[i]) return 0;
    return 1;
  endfunction

  function string bytes_str(byte unsigned a[$]);
    string s = $sformatf("(%0d) ", a.size());
    foreach (a[i]) if (i < 24) s = {s, $sformatf("%02h ", a[i])};
    if (a.size() > 24) s = {s, "..."};
    return s;
  endfunction

  //============================================================== endpoint side
  function void check_req(bit [3:0] a);
    chk(pexp != null && pexp.kind == PE_IN && !pexp.done, "SB_EP_REQ",
        "payload_request without a pending IN token for an enabled endpoint");
    if (pexp != null && pexp.kind == PE_IN) begin
      chk(a == pexp.ep, "SB_EP_ADDR", $sformatf("endpoint_address %0d during payload_request, token was for ep%0d", a, pexp.ep));
      warn(!((pexp.a.stalled && pexp.a.tt != SB_T_ISO) || (!pexp.a.avail && !pexp.a.zlp)), "SB_EP_REQ_STALL",
           "payload_request although the endpoint reports halt / no data");
    end
  endfunction

  function void ep_step();
    sb_evt ev;
    // ---- payload_request: one request per IN packet, only inside an IN transaction -----------
    if (payload_request && !prev_req) begin
      if (rx_done != null) begin           // raised in the rx_eop clock: judged once the token is decoded
        early_req = 1; early_ep = ep_addr;
      end
      else begin
        warn(!rx_in_pkt, "SB_EP_REQ_EARLY", "payload_request raised before the host packet has ended (rx_eop)");
        check_req(ep_addr);
      end
      in_active = 1; in_cur.delete(); in_start = cyc;
    end
    prev_req = payload_request;
    if (payload_in_valid && payload_ready) begin
      if (in_active) begin
        in_cur.push_back(payload_in);
        if (payload_in_last) begin
          ev = new(); ev.d = in_cur; ev.cyc = in_start; in_done_q.push_back(ev);
          in_active = 0; in_cur.delete();
        end
      end
      else chk(0, "SB_IN_STREAM", "payload_in transferred (valid && ready) without a payload_request");
    end

    // ---- in_transaction_ack_valid ------------------------------------------------------------
    if (ack_valid && !prev_ackv) begin
      ev = new(); ev.ep = ep_addr; ev.cyc = cyc; obs_ackv_q.push_back(ev);
    end
    prev_ackv = ack_valid;

    // ---- setup_data stream -----------------------------------------------------------------------
    chk(!(setup_last && !setup_valid), "SB_SETUP_FRAME", "setup_last asserted without setup_valid");
    if (setup_valid) begin
      set_acc.push_back(sdata);
      if (setup_last || set_acc.size() > 8) begin
        chk(setup_last, "SB_SETUP_FRAME", "more than 8 setup bytes without setup_last");
        chk(set_acc.size() == 8, "SB_SETUP_FRAME", $sformatf("SETUP data delivered with %0d bytes, must be 8", set_acc.size()));
        ev = new(); ev.ep = ep_addr; ev.d = set_acc; ev.cyc = cyc; obs_set_q.push_back(ev);
        set_acc.delete();
      end
    end

    // ---- payload_out stream -------------------------------------------------------------------------
    chk(!(pout_last && !pout_valid), "SB_OUT_FRAME", "payload_out_last asserted without payload_out_valid");
    if (pout_valid) begin
      out_acc.push_back(pout);
      if (pout_last) begin
        ev = new(); ev.ep = ep_addr; ev.d = out_acc; ev.cyc = cyc; obs_out_q.push_back(ev);
        out_acc.delete();
      end
    end
  endfunction

  //============================================================== timers and reconciliation
  // A response that starts after the turnaround window but before the host gives up
  // (16 bit times, USB 2.0 7.1.19) is reported as SB_RESP_LATE when it arrives; only a
  // response that never comes before the host timeout is "missing".
  function void timers();
    if (pexp != null && pexp.kind != PE_SILENT && !pexp.done && !pexp.started) begin
      if (cyc - pexp.ref_cyc > to_ok[spd_idx(pexp.speed)]) eval_no_response(pexp);
    end
  endfunction

  // The endpoint side may deliver data / pulses BEFORE the DUT has finished its handshake
  // (the handshake waits for the bus turnaround time), so an observed event is only
  // called "unexpected" after the longest possible turnaround plus the normal slack.
  function int unsigned late_slack();
    return slack + ta_max[SB_LS] + ta_tol;
  endfunction

  function void reconcile(bit final_flush);
    sb_evt e, o;
    string c;
    // ---- SETUP data ------------------------------------------------------------------------------
    while (exp_set_q.size() > 0 && obs_set_q.size() > 0) begin
      e = exp_set_q.pop_front(); o = obs_set_q.pop_front();
      chk(o.ep == e.ep && compare_bytes(o.d, e.d), "SB_SETUP_DELIV",
          $sformatf("setup_data bytes / endpoint_address differ from the SETUP packet\n    wire: ep%0d %s\n    dut : ep%0d %s",
                    e.ep, bytes_str(e.d), o.ep, bytes_str(o.d)));
    end
    if (exp_set_q.size() > 0 && (final_flush || cyc - exp_set_q[0].cyc > slack)) begin
      e = exp_set_q.pop_front();
      chk(0, "SB_SETUP_DELIV", $sformatf("SETUP was ACKed but setup_valid never delivered its 8 bytes (%s)", bytes_str(e.d)));
    end
    if (obs_set_q.size() > 0 && (final_flush || cyc - obs_set_q[0].cyc > late_slack())) begin
      o = obs_set_q.pop_front();
      if (forgive_set > 0) forgive_set--;
      else chk(0, "SB_SETUP_DELIV", $sformatf("setup_valid delivered %s with no accepted SETUP packet", bytes_str(o.d)));
    end
    // ---- OUT payload -------------------------------------------------------------------------------
    while (exp_out_q.size() > 0 && obs_out_q.size() > 0) begin
      e = exp_out_q.pop_front(); o = obs_out_q.pop_front();
      chk(o.ep == e.ep && compare_bytes(o.d, e.d), "SB_OUT_DELIV",
          $sformatf("payload_out data / endpoint_address differ from the accepted OUT packet\n    wire: ep%0d %s\n    dut : ep%0d %s",
                    e.ep, bytes_str(e.d), o.ep, bytes_str(o.d)));
    end
    if (exp_out_q.size() > 0 && (final_flush || cyc - exp_out_q[0].cyc > slack + 2 * exp_out_q[0].d.size())) begin
      e = exp_out_q.pop_front();
      chk(0, "SB_OUT_DELIV", $sformatf("OUT data was accepted but payload_out_valid never delivered it (%s)", bytes_str(e.d)));
    end
    if (obs_out_q.size() > 0 && (final_flush || cyc - obs_out_q[0].cyc > late_slack())) begin
      o = obs_out_q.pop_front();
      if (forgive_out > 0) forgive_out--;
      else
        chk(0, "SB_OUT_DELIV", $sformatf("payload_out_valid delivered %s that was not accepted (duplicate, NAKed, bad CRC ...)", bytes_str(o.d)));
    end
    // ---- in_transaction_ack_valid ---------------------------------------------------------------------
    while (exp_ackv_q.size() > 0 && obs_ackv_q.size() > 0) begin
      e = exp_ackv_q.pop_front(); o = obs_ackv_q.pop_front();
      chk(o.ep == e.ep, "SB_ACKV", $sformatf("in_transaction_ack_valid with endpoint_address %0d, ACKed IN data was ep%0d", o.ep, e.ep));
    end
    if (exp_ackv_q.size() > 0 && (final_flush || cyc - exp_ackv_q[0].cyc > slack)) begin
      e = exp_ackv_q.pop_front();
      chk(0, "SB_ACKV", $sformatf("host ACKed the IN data of ep%0d but in_transaction_ack_valid never pulsed", e.ep));
    end
    if (obs_ackv_q.size() > 0 && (final_flush || cyc - obs_ackv_q[0].cyc > late_slack())) begin
      o = obs_ackv_q.pop_front();
      if (forgive_ackv > 0) forgive_ackv--;
      else chk(0, "SB_ACKV", $sformatf("in_transaction_ack_valid pulsed (ep%0d) without a valid host ACK for IN data", o.ep));
    end
  endfunction

  //============================================================== end of test
  function bit busy();                       // anything still in flight?
    return rx_in_pkt || rx_tail || tx_in_pkt ||
           (pexp != null && pexp.kind != PE_SILENT && !pexp.done) ||
           exp_out_q.size() > 0 || obs_out_q.size() > 0 || exp_set_q.size() > 0 || obs_set_q.size() > 0 ||
           exp_ackv_q.size() > 0 || obs_ackv_q.size() > 0;
  endfunction

  function void finish();
    reconcile(1);
    if (pexp != null && pexp.kind != PE_SILENT && !pexp.done && !pexp.started) begin
      if (cyc - pexp.ref_cyc > to_ok[spd_idx(pexp.speed)]) eval_no_response(pexp);
      else note("test ended inside the response window of the last host packet; not checked");
    end
    if (ackw.valid) note("test ended with IN data waiting for the host ACK");
  endfunction

  function string summary();
    string s = "";
    string k;
    int unsigned total = 0, fails = 0;
    s = "\n  rule id                  checks   failures\n  ------------------------------------------\n";
    if (n_chk.first(k)) begin
      do begin
        s = {s, $sformatf("  %-22s %8d   %8d%s\n", k, n_chk[k], n_fail.exists(k) ? n_fail[k] : 0,
                          (n_sup.exists(k) ? $sformatf("  (%0d more suppressed)", n_sup[k]) : ""))};
        total += n_chk[k]; if (n_fail.exists(k)) fails += n_fail[k];
      end while (n_chk.next(k));
    end
    s = {s, $sformatf("  ------------------------------------------\n  total                  %8d   %8d\n", total, fails)};
    s = {s, "  host packets: "};
    if (n_host.first(k)) begin do s = {s, $sformatf("%s=%0d ", k, n_host[k])}; while (n_host.next(k)); end
    s = {s, "\n  DUT packets : "};
    if (n_dut.first(k)) begin do s = {s, $sformatf("%s=%0d ", k, n_dut[k])}; while (n_dut.next(k)); end
    s = {s, $sformatf("\n  addressed transactions by speed  LS=%0d FS=%0d HS=%0d", n_spd_txn[0], n_spd_txn[1], n_spd_txn[2])};
    s = {s, $sformatf("\n  addressed transactions by type   CTRL=%0d BULK=%0d INT=%0d ISO=%0d\n",
                      n_type_txn[0], n_type_txn[2], n_type_txn[3], n_type_txn[1])};   // CTRL BULK INT ISO
    return s;
  endfunction

endclass
