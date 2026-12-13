`timescale 1ns/1ps
`include "usb_pl_sb_core.sv"

// =============================================================================
// Stand-alone validation harness for usb_pl_sb_core.
//   * cycle accurate HOST model (drives rx_* like the PHY, incl. the extra rx_active clock)
//   * REFERENCE DEVICE written from USB 2.0 chapter 8 (independent of the checker)
//   * +BUG=n switches on one deliberate device bug; the checker must catch it
// =============================================================================
module sb_tb;
  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n = 0;

  // ------------------------------------------------------------------ signals
  logic rx_active = 0, rx_sop = 0, rx_eop = 0, rx_byte_valid = 0;
  logic [7:0] rx_byte = 0;
  logic rx_stuff = 0, rx_sync = 0, rx_align = 0, rx_line = 0;
  logic [1:0] speed = 2'b01;
  logic tx_valid = 0, tx_sop = 0, tx_eop = 0, fbe = 0, tx_ready = 1;
  logic [7:0] tx_byte = 0;
  logic [1:0] tt = 0, tpf = 0;
  logic stalled = 0, space = 1, avail = 0, nyet = 0, send_zlp = 0, underrun = 0, dev_addr_valid = 1;
  logic [6:0] dev_addr = 7'd5;
  logic [15:0] tclr = 0, en = 16'h000F;
  logic [7:0] payload_in = 0;
  logic payload_in_valid = 0, payload_in_last = 0;
  logic payload_request = 0, payload_ready = 0, ack_valid = 0;
  logic [3:0] ep_addr = 0;
  logic [7:0] pout = 0, sdata = 0;
  logic pout_last = 0, pout_valid = 0, setup_valid = 0, setup_last = 0;

  int bug = 0;
  int rdy_mode = 0;          // 1: random tx_byte_ready (never on the sop byte)
  int rdy_low = 0;
  int pace = 0;              // 1: one byte per 8 bit times on rx and tx_byte_ready (real UTMI byte rate): LS 320, FS 40, HS 1 clocks
  int stall = 0;             // with +PACE=1: up to this many extra random clocks of tx_byte_ready low after each accepted byte
  int shortgap = 0;          // 1: host leaves only 2 clocks between its packets (illegal: must give SB_STIM_GAP)
  int sel_ep = 0;            // endpoint the next transaction goes to (drives "avail")


  // ------------------------------------------------------------------ reference device state
  bit d_tog_out[16], d_tog_in[16];
  bit d_unacked[16], d_after_setup[16];
  bit d_ackwait; bit [3:0] d_ackep;
  bit pt_valid, pt_ign; bit [3:0] pt_pid, pt_ep; int pt_age;
  byte unsigned hb[$]; bit hb_on, hb_err;
  byte unsigned ep_pay[16][$];
  int mf[16];
  int rcnt; byte unsigned tq[$]; bit tx_act; int tx_i; bit r_fbe, gap1;
  bit dev_busy;
  int resp_data_cnt; bit last_resp_noniso;
  int cur_in_ep;
  int fs, fi; byte unsigned fdata[$];
  int os, oi, odl; byte unsigned odata[$]; bit [3:0] oep;
  int ss, si, sdl; byte unsigned sdat[$]; bit [3:0] sep;
  int ackv_cnt; bit [3:0] ackv_ep;
  int tok_stray; int hb_age; int force_d; int notail_once;
  bit dup_pending; byte unsigned dup_data[$]; bit [3:0] dup_ep; int dup_dl;

  usb_pl_sb_core sb;
  initial begin
    sb = new();
    sb.enable_out_delivery = 1;
    if ($value$plusargs("VERBOSE=%d", sb.verbose)) ;
  end

  // ------------------------------------------------------------------ checker hookup
  always @(posedge clk) begin
    sb.rst_n = rst_n;
    sb.rx_active = rx_active; sb.rx_sop = rx_sop; sb.rx_eop = rx_eop; sb.rx_byte_valid = rx_byte_valid;
    sb.rx_byte = rx_byte; sb.rx_err = {rx_stuff, rx_sync, rx_align, rx_line};
    sb.speed = speed;
    sb.tx_valid = tx_valid; sb.tx_ready = tx_ready; sb.tx_sop = tx_sop; sb.tx_eop = tx_eop;
    sb.tx_byte = tx_byte; sb.force_bitstuff_err = fbe;
    sb.tt = tt; sb.stalled = stalled; sb.space = space; sb.avail = avail; sb.nyet = nyet;
    sb.send_zlp = send_zlp; sb.underrun = underrun; sb.dev_addr_valid = dev_addr_valid;
    sb.tpf = tpf; sb.dev_addr = dev_addr; sb.tclr = tclr; sb.en = en;
    sb.payload_in = payload_in; sb.payload_in_valid = payload_in_valid; sb.payload_in_last = payload_in_last;
    sb.payload_request = payload_request; sb.payload_ready = payload_ready; sb.ack_valid = ack_valid;
    sb.ep_addr = ep_addr; sb.pout = pout; sb.sdata = sdata; sb.pout_last = pout_last; sb.pout_valid = pout_valid;
    sb.setup_valid = setup_valid; sb.setup_last = setup_last;
    sb.x_tx = $isunknown({tx_valid, tx_sop, tx_eop, tx_byte, fbe});
    sb.x_ep = $isunknown({payload_request, payload_ready, ack_valid, setup_valid, pout_valid});
    sb.step();
  end

  // ------------------------------------------------------------------ packet builders
  function automatic void mk_tok(output byte unsigned b[$], input bit [3:0] pid, input bit [6:0] a,
                                 input bit [3:0] e, input bit badcrc);
    bit [4:0] c;
    c = sb_crc5({e, a});
    if (badcrc) c ^= 5'h01;
    b.delete();
    b.push_back({~pid, pid}); b.push_back({e[0], a}); b.push_back({c, e[3:1]});
  endfunction

  function automatic void mk_data(output byte unsigned q[$], input bit [3:0] pid, input byte unsigned pay[$],
                                  input bit badcrc);
    bit [15:0] c;
    q.delete();
    q.push_back({~pid, pid});
    foreach (pay[i]) q.push_back(pay[i]);
    c = sb_crc16(pay, 0, pay.size());
    if (badcrc) c ^= 16'h0100;
    q.push_back(c[7:0]); q.push_back(c[15:8]);
  endfunction

  function automatic void mk_hs(output byte unsigned q[$], input bit [3:0] pid);
    q.delete(); q.push_back({~pid, pid});
  endfunction

  function automatic void pat(output byte unsigned q[$], input int n, input int base);
    q.delete();
    for (int i = 0; i < n; i++) q.push_back(byte'((base + i) & 255));
  endfunction

  // ------------------------------------------------------------------ host model
  int hx_err_at = -1;            // byte index that carries a PHY error flag
  int hx_err_kind = 0;           // 0 stuff, 1 sync, 2 align, 3 line
  int hx_trunc = -1;             // drop rx_active (no rx_eop) after this many bytes
  int hx_tail_err = 0;           // raise an error flag in the extra rx_active clock
  int hx_nosop = 0;

  function automatic int byte_per();
    case (speed) 2'b00: return 320; 2'b01: return 40; default: return 1; endcase
  endfunction

  task automatic idle(input int n);
    repeat (n) @(posedge clk);
  endtask

  task automatic hsend(input byte unsigned b[$]);
    int n = b.size();
    for (int i = 0; i < n; i++) begin
      @(posedge clk);
      if (hx_trunc >= 0 && i == hx_trunc) begin
        rx_active <= 0; rx_byte_valid <= 0; rx_sop <= 0; rx_eop <= 0;
        rx_stuff <= 0; rx_sync <= 0; rx_align <= 0; rx_line <= 0;
        hx_trunc = -1; hx_err_at = -1;
        return;
      end
      rx_active <= 1; rx_byte_valid <= 1; rx_byte <= b[i];
      rx_sop <= (i == 0) && !hx_nosop; rx_eop <= (i == n - 1);
      rx_stuff <= (i == hx_err_at) && hx_err_kind == 0;
      rx_sync  <= (i == hx_err_at) && hx_err_kind == 1;
      rx_align <= (i == hx_err_at) && hx_err_kind == 2;
      rx_line  <= (i == hx_err_at) && hx_err_kind == 3;
      if (pace != 0 && i != n - 1) begin
        repeat (byte_per() - 1) begin
          @(posedge clk);
          rx_sop <= 0; rx_eop <= 0; rx_byte_valid <= 0; rx_active <= 1;
          rx_stuff <= 0; rx_sync <= 0; rx_align <= 0; rx_line <= 0;
        end
      end
    end
    if (notail_once == 1) begin notail_once = 2; @(posedge clk); rx_sop <= 0; rx_eop <= 0; rx_byte_valid <= 0; rx_active <= 0; return; end
    @(posedge clk);                        // the extra rx_active clock after rx_eop
    rx_sop <= 0; rx_eop <= 0; rx_byte_valid <= 0; rx_active <= 1;
    rx_stuff <= (hx_tail_err == 1); rx_sync <= 0; rx_align <= 0; rx_line <= 0;
    @(posedge clk);
    rx_active <= 0; rx_stuff <= 0;
    hx_err_at = -1; hx_tail_err = 0; hx_nosop = 0;
  endtask

  function automatic int gap_tok();       // host gap token -> data  (about 4 bit times at 60 MHz)
    if (shortgap != 0) return 2;
    case (speed) 2'b00: return 160; 2'b01: return 20; default: return 14; endcase   // spec min LS/FS 2 bit times, HS 88 bit times (11 clk)
  endfunction
  function automatic int gap_ack();       // host gap data -> ACK    (about 4 bit times at 60 MHz)
    case (speed) 2'b00: return 160; 2'b01: return 20; default: return 4; endcase
  endfunction
  function automatic int gap_to();        // host waits this long for an answer that never comes
    case (speed) 2'b00: return 800; 2'b01: return 100; default: return 110; endcase
  endfunction
  function automatic int gap_next();      // gap between transactions
    case (speed) 2'b00: return 300; 2'b01: return 40; default: return 15; endcase
  endfunction

  // wait until the device has finished whatever it decided to answer
  task automatic settle();
    idle(3);
    if (!dev_busy) idle(gap_to());
    while (dev_busy) @(posedge clk);
    idle(gap_next());
  endtask

  // ---- complete transactions ---------------------------------------------------------------
  byte unsigned tmp[$], tmp2[$];

  task automatic target(input int ep, input int ttv);
    sel_ep = ep;
    @(posedge clk); tt <= ttv[1:0];
    idle(2);
  endtask

  task automatic t_sof(input int frame);
    bit [4:0] c;
    c = sb_crc5(11'(frame));
    tmp.delete(); tmp.push_back(8'hA5); tmp.push_back(frame[7:0]); tmp.push_back({c, frame[10:8]});
    hsend(tmp);
    idle(gap_next());
  endtask

  task automatic t_tok(input bit [3:0] pid, input int a, input int e, input bit bad);
    mk_tok(tmp, pid, 7'(a), 4'(e), bad);
    hsend(tmp);
  endtask

  task automatic t_setup(input int ep, input byte unsigned pay[$], input bit [3:0] dpid, input bit badcrc);
    t_tok(4'b1101, dev_addr, ep, 0);
    idle(gap_tok());
    mk_data(tmp2, dpid, pay, badcrc);
    hsend(tmp2);
    settle();
  endtask

  task automatic t_out(input int ep, input byte unsigned pay[$], input bit [3:0] dpid, input bit badcrc);
    t_tok(4'b0001, dev_addr, ep, 0);
    idle(gap_tok());
    mk_data(tmp2, dpid, pay, badcrc);
    hsend(tmp2);
    settle();
  endtask

  task automatic t_ping(input int ep);
    t_tok(4'b0100, dev_addr, ep, 0);
    settle();
  endtask

  // IN transaction; ack=1 -> host ACKs data, 0 -> host stays silent
  task automatic t_in(input int ep, input bit ack);
    t_tok(4'b1001, dev_addr, ep, 0);
    settle();
  endtask

  task automatic t_in_ack(input int ep, input bit ack);
    int was;
    was = resp_data_cnt;
    t_tok(4'b1001, dev_addr, ep, 0);
    idle(3);
    if (!dev_busy) idle(gap_to());
    while (dev_busy) @(posedge clk);
    if (ack && resp_data_cnt != was && last_resp_noniso) begin
      idle(gap_ack());
      mk_hs(tmp, 4'b0010);
      hsend(tmp);
    end
    idle(gap_next());
  endtask

  task automatic cfg(input bit st, input bit sp, input bit ny, input bit zl, input bit ur);
    @(posedge clk);
    stalled <= st; space <= sp; nyet <= ny; send_zlp <= zl; underrun <= ur;
    idle(2);
  endtask

  task automatic do_rst();
    idle(5);
    rst_n <= 0; idle(4); rst_n <= 1; idle(6);
  endtask

  task automatic pulse_tclr(input int ep);
    @(posedge clk); tclr <= (16'h1 << ep);
    @(posedge clk); tclr <= 0;
    idle(3);
  endtask

  // =============================================================================
  // REFERENCE DEVICE (USB 2.0 chapter 8 behaviour)
  // =============================================================================
  function automatic int d_choose(input bit [1:0] sp);
    int lo, hi;
    case (sp) 2'b00: begin lo = 90; hi = 250; end      // 60 MHz windows: LS 80..260
              2'b01: begin lo = 12; hi = 30;  end      //                 FS 10..32
              default: begin lo = 2; hi = 22; end endcase  //             HS 1..24
    return $urandom_range(hi, lo);
  endfunction

  // schedule a response; d = clocks from the host rx_eop clock to the first byte transfer
  function automatic void respond(input byte unsigned q[$], input bit fbe_last);
    int d;
    d = d_choose(speed);
    if (bug == 9)  d = (speed == 2'b00) ? 40 : (speed == 2'b01) ? 5 : 1;       // too early (not detectable at HS: window 1 clk)
    if (bug == 10) d = (speed == 2'b00) ? 330 : (speed == 2'b01) ? 50 : 60;    // too late
    if (force_d != 0) begin d = force_d; force_d = 0; end
    tq = q; rcnt = d - 1; r_fbe = fbe_last;
    if (rcnt < 1) rcnt = 1;
  endfunction

  function automatic bit [3:0] iso_pid(input int ep);
    if (speed != 2'b10 || tpf == 0 || bug == 49) return 4'b0011;
    if (tpf == 1) return (mf[ep] == 0) ? 4'b1011 : 4'b0011;
    return (mf[ep] == 0) ? 4'b0111 : (mf[ep] == 1) ? 4'b1011 : 4'b0011;
  endfunction

  function automatic void dev_in(input int ep);
    byte unsigned pay[$], q[$];
    bit [3:0] pid;
    bit bcrc, ur;
    bit isoe;
    isoe = (tt == 3);
    cur_in_ep = ep;
    if (!isoe && stalled) begin
      mk_hs(q, (bug == 15) ? 4'b1010 : 4'b1110);            // STALL (bug15: NAK)
      respond(q, 0); last_resp_noniso = 0;
      return;
    end
    if (bug == 6 && avail && !send_zlp && !isoe) begin       // NAK although data is available
      mk_hs(q, 4'b1010); respond(q, 0); last_resp_noniso = 0; return;
    end
    if (send_zlp || avail) begin
      pay.delete();
      if (!send_zlp) pay = ep_pay[ep];
      if (bug == 48 && send_zlp) begin pay.delete(); for (int i = 0; i < 4; i++) pay.push_back(8'h5A); end
      if (bug == 62 && d_unacked[ep] && pay.size() > 0) pay[0] = pay[0] ^ 8'h01;
      if (bug == 27 && !send_zlp) pay.delete();                       // ZLP although data is available
      if (bug == 4 && pay.size() > 2) pay[1] = pay[1] ^ 8'h10;        // payload corrupted
      if (bug == 5 && pay.size() > 0) pay.push_back(8'hEE);           // one byte too many
      if (bug == 28 && !send_zlp) begin pay = ep_pay[ep]; while (pay.size() < ((speed == 2'b00) ? 9 : 65)) pay.push_back(8'h77); end
      pid = isoe ? iso_pid(ep) : (d_tog_in[ep] ? 4'b1011 : 4'b0011);
      if (bug == 1 && !isoe) pid = d_tog_in[ep] ? 4'b0011 : 4'b1011;                  // wrong data PID
      if (bug == 2 && !isoe && d_unacked[ep]) pid = d_tog_in[ep] ? 4'b0011 : 4'b1011; // retry with other PID
      if (bug == 31 && speed != 2'b10 && !isoe) pid = 4'b0111;                         // DATA2 below high speed
      if (bug == 30 && !isoe && d_after_setup[ep]) pid = 4'b0011;                      // DATA0 after SETUP
      ur = underrun;
      bcrc = ur && (speed == 2'b10);
      if (bug == 3) bcrc = 1;                                          // CRC16 always wrong
      if (bug == 26 && ur) bcrc = 0;                                   // underrun not signalled
      mk_data(q, pid, pay, bcrc);
      respond(q, (ur && (speed != 2'b10) && bug != 26) || (bug == 50 && !ur));
      last_resp_noniso = !isoe;
      if (!isoe) begin d_unacked[ep] = 1; d_after_setup[ep] = 0; end else mf[ep]++;
      resp_data_cnt++;
      if (!send_zlp && bug != 58) begin fdata = ep_pay[ep]; fs = 1; end   // endpoint payload stream
    end
    else if (isoe) begin
      if (bug == 37) begin mk_hs(q, 4'b1010); respond(q, 0); last_resp_noniso = 0; end   // NAK on isochronous IN
    end
    else begin
      mk_hs(q, 4'b1010); respond(q, 0); last_resp_noniso = 0;           // no data: NAK
    end
  endfunction

  function automatic void deliver_out_later(input byte unsigned d[$], input int ep);
    if (d.size() == 0) return;
    odata = d; oep = ep[3:0]; os = 1; odl = 3;
  endfunction

  function automatic void dev_out(input int ep, input bit [3:0] dpid, input byte unsigned pay[$], input bit is_setup);
    byte unsigned q[$];
    bit match, hsnyet;
    int maxp;
    if (tt == 3 && !is_setup) begin                       // isochronous OUT: no handshake
      if (bug == 38) begin mk_hs(q, 4'b0010); respond(q, 0); end
      else deliver_out_later(pay, ep);
      return;
    end
    if (is_setup) begin
      if (tt != 0 || dpid != 4'b0011 || pay.size() != 8) return;
      if (bug == 8) return;                               // no ACK for SETUP
      mk_hs(q, (bug == 13) ? 4'b1010 : (bug == 51 && stalled) ? 4'b1110 : 4'b0010);
      respond(q, 0);
      d_tog_out[ep] = 1; d_tog_in[ep] = 1; d_after_setup[ep] = 1; d_unacked[ep] = 0; ep_pay[ep].delete();
      if (bug == 30) d_tog_in[ep] = 0;
      if (bug != 24) begin
        sdat = pay; if (bug == 23) sdat[3] = sdat[3] ^ 8'h01;
        if (bug == 44) sdat.pop_back();
        sep = ep[3:0]; ss = 1; sdl = 3;
        if (bug == 55) begin dup_pending = 1; dup_data = pay; dup_ep = ep[3:0]; dup_dl = 40; end
      end
      return;
    end
    case (speed) 2'b00: maxp = 8; 2'b01: maxp = 64; default: maxp = (tt == 0) ? 64 : (tt == 1) ? 512 : 1024; endcase
    if (pay.size() > maxp) begin
      if (bug == 29) begin mk_hs(q, 4'b0010); respond(q, 0); end     // ACKs an oversize packet
      return;
    end
    match = ((dpid == 4'b1011) == d_tog_out[ep]);
    hsnyet = (speed == 2'b10) && (tt == 0 || tt == 1 || (bug == 61 && tt == 2));
    if (stalled)       begin mk_hs(q, (bug == 52) ? 4'b0010 : 4'b1110); respond(q, 0); end
    else if (!space && match) begin mk_hs(q, 4'b1010); respond(q, 0); end
    else if (match && nyet && hsnyet) begin
      mk_hs(q, 4'b0110); respond(q, 0);
      d_tog_out[ep] = ~d_tog_out[ep]; deliver_out_later(pay, ep);
    end
    else if (match) begin
      mk_hs(q, 4'b0010);
      if (bug == 16 && nyet) mk_hs(q, 4'b0110);                      // NYET at any speed
      if (bug == 17) q[0] = 8'h12;                                   // bad PID check field
      if (bug == 18) q.push_back(8'h00);                             // 2 byte handshake
      respond(q, 0);
      d_tog_out[ep] = ~d_tog_out[ep]; deliver_out_later(pay, ep);
      if (bug == 33 && pay.size() > 0) begin dup_pending = 1; dup_data = pay; dup_ep = ep[3:0]; dup_dl = 40; end
    end
    else begin                                                       // sequence mismatch: ACK, discard
      mk_hs(q, (bug == 14) ? 4'b1010 : 4'b0010); respond(q, 0);
      if (bug == 54) deliver_out_later(pay, ep);
    end
  endfunction

  function automatic bit crc5_ok(input byte unsigned b[$]);
    bit [10:0] f;
    f = {b[2][2:0], b[1]};
    return (b[2][7:3] == sb_crc5(f));
  endfunction

  function automatic bit crc16_ok(input byte unsigned b[$]);
    int n = b.size();
    return ({b[n-1], b[n-2]} == sb_crc16(b, 1, n - 3));
  endfunction

  function automatic void handle_pkt();
    byte unsigned q[$], pay[$];
    bit [3:0] pid;
    bit pid_ok;
    int n;
    bit [6:0] a; bit [3:0] e;
    n = hb.size();
    pid = hb[0][3:0]; pid_ok = (hb[0][7:4] == ~hb[0][3:0]);
    if (!pid_ok || hb_err) begin
      if (bug == 35 && hb_err && pt_valid && !pt_ign && n >= 3) begin mk_hs(q, 4'b0010); respond(q, 0); end
      if (bug == 36 && !pid_ok) begin mk_hs(q, 4'b0010); respond(q, 0); end
      pt_valid = 0; d_ackwait = 0; return;
    end
    case (pid)
      4'b1001, 4'b0001, 4'b1101, 4'b0100: begin           // IN OUT SETUP PING
        d_ackwait = 0;
        if (n != 3 || !crc5_ok(hb)) begin
          pt_valid = 0;
          if (bug == 34 && n == 3) begin mk_hs(q, 4'b1010); respond(q, 0); end    // answers a token with bad CRC5
          return;
        end
        a = hb[1][6:0]; e = {hb[2][2:0], hb[1][7]};
        if (a != dev_addr || !en[e]) begin
          pt_valid = 0;
          if (bug == 11 && pid == 4'b1001) begin mk_hs(q, 4'b1010); respond(q, 0); end   // answers foreign IN
          if (pid == 4'b0001 || pid == 4'b1101) begin pt_valid = 1; pt_ign = 1; pt_age = 0; end
          return;
        end
        if (pid == 4'b1001) begin pt_valid = 0; dev_in(e); end
        else if (pid == 4'b0100) begin
          pt_valid = 0;
          if (bug == 47 && speed != 2'b10) begin mk_hs(q, 4'b0010); respond(q, 0); end
          if (speed == 2'b10 && (tt == 0 || tt == 1)) begin
            mk_hs(q, stalled ? 4'b1110 : (space ? ((bug == 32) ? 4'b1010 : 4'b0010) : ((bug == 32) ? 4'b0010 : 4'b1010)));
            respond(q, 0);
          end
        end
        else begin
          pt_valid = 1; pt_ign = 0; pt_pid = pid; pt_ep = e; pt_age = 0;
          if (bug == 45 && pid == 4'b0001) begin mk_hs(q, 4'b1010); force_d = gap_tok() + 6; respond(q, 0); end
        end
      end
      4'b0101: begin                                        // SOF
        d_ackwait = 0; pt_valid = 0;
        if (n == 3 && crc5_ok(hb)) begin
          for (int i = 0; i < 16; i++) mf[i] = 0;
          if (bug == 12) begin mk_hs(q, 4'b0010); respond(q, 0); end
          if (bug == 43) begin fdata.delete(); fdata.push_back(8'h11); fs = 1; cur_in_ep = 0; end
        end
      end
      4'b0011, 4'b1011: begin                               // DATA0 / DATA1
        d_ackwait = 0;
        if (pt_valid && !pt_ign && n >= 3 && crc16_ok(hb) && hb_age < tok_stray) begin
          pay.delete();
          for (int i = 1; i + 2 < n; i++) pay.push_back(hb[i]);
          dev_out(pt_ep, pid, pay, pt_pid == 4'b1101);
        end
        else if (bug == 7 && pt_valid && !pt_ign && n >= 3 && !crc16_ok(hb)) begin
          mk_hs(q, 4'b0010); respond(q, 0);                 // ACKs data with a bad CRC16
        end
        pt_valid = 0;
      end
      4'b0010: begin                                        // ACK
        pt_valid = 0;
        if (d_ackwait && n == 1) begin
          if (bug != 40) begin d_tog_in[d_ackep] = ~d_tog_in[d_ackep]; d_unacked[d_ackep] = 0; ep_pay[d_ackep].delete(); end
          if (bug != 25) begin ackv_cnt = 3; ackv_ep = d_ackep; end
        end
        d_ackwait = 0;
      end
      default: begin pt_valid = 0; d_ackwait = 0; end
    endcase
  endfunction

  always @(posedge clk) begin
    ack_valid <= 0; setup_valid <= 0; setup_last <= 0; pout_valid <= 0; pout_last <= 0;
    payload_request <= 0; payload_in_valid <= 0; payload_in_last <= 0;
    if (!rst_n) begin
      for (int i = 0; i < 16; i++) begin d_tog_out[i] = 0; d_tog_in[i] = 0; d_unacked[i] = 0; mf[i] = 0; d_after_setup[i] = 0; end
      d_ackwait = 0; pt_valid = 0; hb_on = 0; rcnt = 0; tx_act = 0; fs = 0; os = 0; ss = 0; ackv_cnt = 0; gap1 = 0;
      tx_valid <= (bug == 57); tx_sop <= 0; tx_eop <= 0; fbe <= 0; payload_ready <= 0; dup_pending = 0; force_d = 0;
      dev_busy = 0;
    end
    else begin
      case (speed) 2'b00: tok_stray = 720; 2'b01: tok_stray = 90; default: tok_stray = 102; endcase
      if (pt_valid) pt_age++;
      // ---- host packet collection (independent of the checker) ----
      if (rx_active && rx_sop) begin hb.delete(); hb_on = 1; hb_err = 0; hb_age = pt_age; end
      if (hb_on) begin
        if (rx_stuff | rx_sync | rx_align | rx_line) hb_err = 1;
        if (rx_byte_valid) hb.push_back(rx_byte);
        if (rx_eop) begin hb_on = 0; handle_pkt(); end
        else if (!rx_active) begin hb_on = 0; pt_valid = 0; d_ackwait = 0; end
      end
      // ---- toggle clear pulses ----
      for (int i = 0; i < 16; i++) if (tclr[i] && bug != 39) begin d_tog_in[i] = 0; d_tog_out[i] = 0; d_unacked[i] = 0; end
      // ---- endpoint IN stream ----
      if (fs == 1) begin payload_request <= 1; fs = 2; fi = 0; ep_addr <= (bug == 59) ? (cur_in_ep[3:0] ^ 4'h1) : cur_in_ep[3:0]; end
      else if (fs == 2) begin
        payload_ready <= 1;
        payload_in_valid <= 1; payload_in <= fdata[fi]; payload_in_last <= (fi == fdata.size() - 1);
        fi++;
        if (fi == fdata.size()) fs = 3;
      end
      else if (fs == 3) begin payload_ready <= 0; fs = 0; end
      // ---- OUT delivery stream ----
      if (os == 1) begin if (odl > 0) odl--; else begin os = 2; oi = 0; end end
      if (os == 2) begin
        ep_addr <= oep; pout_valid <= 1; pout <= odata[oi]; pout_last <= (oi == odata.size() - 1);
        oi++; if (oi == odata.size()) os = 0;
      end
      if (dup_pending) begin
        if (dup_dl > 0) dup_dl--;
        else if (bug == 55 && ss == 0) begin sdat = dup_data; sep = dup_ep; ss = 2; si = 0; dup_pending = 0; end
        else if (bug != 55 && os == 0) begin odata = dup_data; oep = dup_ep; os = 2; oi = 0; dup_pending = 0; end
      end
      // ---- SETUP delivery stream ----
      if (ss == 1) begin if (sdl > 0) sdl--; else begin ss = 2; si = 0; end end
      if (ss == 2) begin
        ep_addr <= sep; setup_valid <= 1; sdata <= sdat[si]; setup_last <= (si == sdat.size() - 1);
        si++; if (si == sdat.size()) ss = 0;
      end
      // ---- in_transaction_ack_valid ----
      if (ackv_cnt > 0) begin
        ackv_cnt--;
        if (ackv_cnt == 0) begin ack_valid <= 1; ep_addr <= (bug == 42) ? (ackv_ep ^ 4'h1) : ackv_ep; end
      end
      // ---- avail follows the endpoint queue of the selected endpoint ----
      avail <= (ep_pay[sel_ep].size() > 0);
      // ---- response countdown and tx engine ----
      if (rcnt > 0) begin
        rcnt--;
        if (rcnt == 0) begin
          tx_act = 1; tx_i = 0; gap1 = 0;
          tx_valid <= 1; tx_byte <= tq[0]; tx_sop <= (bug == 19) ? 1'b0 : (bug == 41) ? 1'bx : 1'b1; tx_eop <= (tq.size() == 1);
          fbe <= (tq.size() == 1) && r_fbe;
          if (rdy_mode == 1 || pace != 0) begin tx_ready <= 1; rdy_low = 0; end
          if (last_resp_noniso && tq.size() > 1) begin d_ackwait = 1; d_ackep = cur_in_ep[3:0]; end
        end
      end
      else if (tx_act) begin
        if (rdy_mode == 1) tx_ready <= ($urandom_range(9, 0) < 7);
        if (pace != 0 && rdy_mode != 1) begin
          if (rdy_low > 0) begin rdy_low--; tx_ready <= (rdy_low == 0); end
        end
        if (gap1) begin gap1 = 0; tx_valid <= 1; end
        else if (tx_valid && tx_ready) begin
          if (pace != 0 && rdy_mode != 1) begin
            rdy_low = byte_per() - 1 + ((stall > 0) ? $urandom_range(stall, 0) : 0);
            if (rdy_low > 0) tx_ready <= 0;
          end
          tx_i++;
          if (tx_i >= tq.size()) begin
            tx_act = 0; tx_valid <= 0; tx_sop <= 0; tx_eop <= 0; fbe <= 0;
            if (rdy_mode == 1 || pace != 0) begin tx_ready <= 1; rdy_low = 0; end
          end
          else begin
            tx_byte <= tq[tx_i]; tx_sop <= 0; tx_eop <= (tx_i == tq.size() - 1);
            fbe <= (tx_i == tq.size() - 1) && r_fbe;
            if (bug == 20 && tx_i == 2) begin tx_valid <= 0; gap1 = 1; end   // valid drops inside the packet
          end
        end
        else if (!tx_ready && bug == 21) tx_byte <= tx_byte ^ 8'h01;        // byte changes while stalled
      end
      dev_busy = (rcnt > 0) || tx_act || (fs != 0) || (os != 0) || (ss != 0) || (ackv_cnt > 0) || dup_pending;
    end
  end
  // =============================================================================
  // SCENARIOS
  // =============================================================================
  localparam bit [3:0] DATA0 = 4'b0011, DATA1 = 4'b1011;
  byte unsigned P[$], P2[$], S8[$];

  task automatic qin(input int ep, input int n, input int base);
    byte unsigned q[$];
    pat(q, n, base);
    ep_pay[ep] = q;
    idle(2);
  endtask

  task automatic setup8(input bit dirin, input int len);
    S8.delete();
    S8 = '{dirin ? 8'h80 : 8'h00, 8'h06, 8'h00, 8'h01, 8'h00, 8'h00, len[7:0], len[15:8]};
  endtask

  task automatic raw(input byte unsigned b[$]);
    hsend(b);
    settle();
  endtask

  // ---- negative stimulus block: every one of these must get NO answer -------------------
  task automatic negatives(input int ep, input int ttv);
    byte unsigned b[$];
    target(ep, ttv); cfg(0, 1, 0, 0, 0);
    qin(ep, 8, 8'hA0);
    // bad CRC5 on IN / OUT / SETUP / PING
    t_tok(4'b1001, dev_addr, ep, 1); settle();
    t_tok(4'b0001, dev_addr, ep, 1); idle(gap_tok()); pat(P, 8, 1); mk_data(P2, DATA1, P, 0); raw(P2);
    t_tok(4'b1101, dev_addr, ep, 1); idle(gap_tok()); setup8(1, 18); mk_data(P2, DATA0, S8, 0); raw(P2);
    // wrong address (IN, OUT+DATA, SETUP+DATA, PING)
    t_tok(4'b1001, dev_addr + 1, ep, 0); settle();
    t_tok(4'b0001, dev_addr + 1, ep, 0); idle(gap_tok()); mk_data(P2, DATA1, P, 0); raw(P2);
    t_tok(4'b1101, 0, ep, 0); idle(gap_tok()); mk_data(P2, DATA0, S8, 0); raw(P2);
    // disabled endpoint
    t_tok(4'b1001, dev_addr, 9, 0); settle();
    t_tok(4'b0001, dev_addr, 9, 0); idle(gap_tok()); mk_data(P2, DATA1, P, 0); raw(P2);
    // bad PID check field on a token and on a data packet
    mk_tok(b, 4'b1001, dev_addr, ep, 0); b[0] = b[0] ^ 8'h10; raw(b);
    mk_tok(b, 4'b0001, dev_addr, ep, 0); b[0] = {b[0][3:0], b[0][3:0]}; raw(b);
    t_tok(4'b0001, dev_addr, ep, 0); idle(gap_tok()); mk_data(P2, DATA1, P, 0); P2[0] = P2[0] ^ 8'h80; raw(P2);
    // bad CRC16 on OUT data
    t_tok(4'b0001, dev_addr, ep, 0); idle(gap_tok()); mk_data(P2, DATA1, P, 1); raw(P2);
    // DATA without a token, and data arriving after the packet timeout
    mk_data(P2, DATA1, P, 0); raw(P2);
    t_tok(4'b0001, dev_addr, ep, 0); idle((speed == 2'b00) ? 1400 : (speed == 2'b01) ? 190 : 220);
    mk_data(P2, DATA1, P, 0); raw(P2);
    // PHY error flags inside a data packet / in the token
    for (int k = 0; k < 4; k++) begin
      t_tok(4'b0001, dev_addr, ep, 0); idle(gap_tok());
      hx_err_at = 3; hx_err_kind = k; mk_data(P2, DATA1, P, 0); raw(P2);
      hx_err_at = 1; hx_err_kind = k; t_tok(4'b1001, dev_addr, ep, 0); settle();
    end
    // truncated packets
    t_tok(4'b0001, dev_addr, ep, 0); idle(gap_tok()); hx_trunc = 4; mk_data(P2, DATA1, P, 0); raw(P2);
    hx_trunc = 2; t_tok(4'b1001, dev_addr, ep, 0); settle();
    // SOF in between is never answered
    t_sof(100); t_sof(101);
    // a clean packet after all that must still work (queue still holds data)
    t_in_ack(ep, 1);
    // PING at a non HS speed or to a non bulk/control endpoint is ignored
    if (speed != 2'b10) begin t_ping(ep); end
  endtask

  task automatic ctrl_scen(input bit [1:0] sp);
    int m0 = (sp == 2'b00) ? 8 : 64;
    target(0, 0); cfg(0, 1, 0, 0, 0);
    // ---- control read, three data packets + NAK + status ----
    setup8(1, 3 * m0 - 3);
    t_setup(0, S8, DATA0, 0);
    qin(0, m0, 8'h10); t_in_ack(0, 1);
    qin(0, m0, 8'h50); t_in_ack(0, 1);
    qin(0, m0 - 3, 8'h90); t_in_ack(0, 1);
    t_in_ack(0, 1);                                   // nothing left: NAK
    pat(P, 0, 0); t_out(0, P, DATA1, 0);              // status stage
    // ---- IN retry (no host ACK) ----
    setup8(1, 8); t_setup(0, S8, DATA0, 0);
    qin(0, 8, 8'h20); t_in_ack(0, 0); t_in_ack(0, 0); t_in_ack(0, 1);
    pat(P, 0, 0); t_out(0, P, DATA1, 0);
    // ---- control write with duplicate and short packet ----
    setup8(0, 2 * m0 + 3); t_setup(0, S8, DATA0, 0);
    pat(P, m0, 8'h30); t_out(0, P, DATA1, 0);
    pat(P, m0, 8'h60); t_out(0, P, DATA0, 0);
    t_out(0, P, DATA0, 0);                             // host missed the ACK: duplicate -> ACK, no new data
    pat(P, 3, 8'h70);  t_out(0, P, DATA1, 0);
    cfg(0, 1, 0, 1, 0); t_in_ack(0, 1); cfg(0, 1, 0, 0, 0);     // status ZLP
    // ---- no buffer space -> NAK, then accepted ----
    setup8(0, 8); t_setup(0, S8, DATA0, 0);
    pat(P, 8, 8'h40);
    cfg(0, 0, 0, 0, 0); t_out(0, P, DATA1, 0); t_out(0, P, DATA1, 0);
    cfg(0, 1, 0, 0, 0); t_out(0, P, DATA1, 0);
    cfg(0, 1, 0, 1, 0); t_in_ack(0, 1); cfg(0, 1, 0, 0, 0);
    // ---- halted control endpoint: IN/OUT -> STALL, SETUP still ACKed ----
    cfg(1, 1, 0, 0, 0);
    qin(0, 8, 8'h11); t_in_ack(0, 1);
    pat(P, 8, 8'h22); t_out(0, P, DATA1, 0);
    setup8(1, 8); t_setup(0, S8, DATA0, 0);
    cfg(0, 1, 0, 0, 0); ep_pay[0].delete(); idle(2);
    // ---- SETUP with wrong data PID / wrong length is ignored ----
    t_setup(0, S8, DATA1, 0);
    pat(P, 7, 0); t_setup(0, P, DATA0, 0);
    t_setup(0, S8, DATA0, 1);
    // ---- new SETUP in the middle of a transfer ----
    setup8(1, 64); t_setup(0, S8, DATA0, 0);
    qin(0, 8, 8'h77); t_in_ack(0, 0);
    setup8(0, 8);  t_setup(0, S8, DATA0, 0);          // aborts the read, restarts toggles
    pat(P, 8, 8'h88); t_out(0, P, DATA1, 0);
    cfg(0, 1, 0, 1, 0); t_in_ack(0, 1); cfg(0, 1, 0, 0, 0);
    // ---- underrun on IN: corrupted packet, host does not ACK, then a good retry ----
    setup8(1, 8); t_setup(0, S8, DATA0, 0);
    qin(0, 8, 8'hC0);
    cfg(0, 1, 0, 0, 1); t_in_ack(0, 0);
    cfg(0, 1, 0, 0, 0); t_in_ack(0, 1);
    pat(P, 0, 0); t_out(0, P, DATA1, 0);
    // ---- toggle clear pulse ----
    qin(0, 8, 8'h31); t_in_ack(0, 1); pulse_tclr(0);
    qin(0, 8, 8'h41); t_in_ack(0, 1);
    if (sp != 2'b10) begin setup8(0, 8); t_setup(0, S8, DATA0, 0); cfg(0, 1, 1, 0, 0); pat(P, 8, 8'h27); t_out(0, P, DATA1, 0); cfg(0, 1, 0, 0, 0); cfg(0, 1, 0, 1, 0); t_in_ack(0, 1); cfg(0, 1, 0, 0, 0); end
    // ---- HS specific: NYET, PING ----
    if (sp == 2'b10) begin
      setup8(0, 128); t_setup(0, S8, DATA0, 0);
      pat(P, 64, 8'h00);
      cfg(0, 1, 1, 0, 0); t_out(0, P, DATA1, 0);      // NYET
      cfg(0, 0, 0, 0, 0); t_ping(0);                  // NAK
      cfg(0, 1, 0, 0, 0); t_ping(0);                  // ACK
      cfg(0, 1, 0, 0, 0); t_out(0, P, DATA0, 0);      // ACK
      cfg(1, 1, 0, 0, 0); t_ping(0); cfg(0, 1, 0, 0, 0);
    end
    negatives(0, 0);
    // ---- reset in the middle: toggles restart at DATA0 ----
    qin(0, 8, 8'h55); t_in_ack(0, 0);
    do_rst();
    qin(0, 8, 8'h56); t_in_ack(0, 1);
  endtask

  task automatic intr_scen(input bit [1:0] sp);
    int m = (sp == 2'b00) ? 8 : (sp == 2'b01) ? 64 : 64;
    target(1, 2); cfg(0, 1, 0, 0, 0);
    if (sp == 2'b10) tpf <= 2'd1;
    t_in_ack(1, 1);                                    // NAK, nothing queued
    qin(1, m, 8'h10); t_in_ack(1, 1);
    qin(1, 4, 8'h30); t_in_ack(1, 1);
    qin(1, 1, 8'h40); t_in_ack(1, 1);
    qin(1, 8, 8'h50); t_in_ack(1, 0); t_in_ack(1, 0); t_in_ack(1, 1);    // retry twice
    cfg(0, 1, 0, 1, 0); t_in_ack(1, 1); cfg(0, 1, 0, 0, 0);               // ZLP
    cfg(1, 1, 0, 0, 0); qin(1, 8, 8'h60); t_in_ack(1, 1);                 // halted -> STALL
    pat(P, 8, 8'h70); t_out(1, P, DATA0, 0);
    cfg(0, 1, 0, 0, 0); pulse_tclr(1);                                    // halt cleared: toggle restarts
    t_in_ack(1, 1);
    pat(P, 8, 8'h70); t_out(1, P, DATA0, 0);
    pat(P, 8, 8'h80); t_out(1, P, DATA1, 0);
    t_out(1, P, DATA1, 0);                                                // duplicate
    pat(P, 0, 0);     t_out(1, P, DATA0, 0);                              // ZLP out
    pat(P, m, 8'h90); t_out(1, P, DATA1, 0);                              // max packet
    pat(P, m + 1, 8'h90); t_out(1, P, DATA0, 0);                          // oversize: no ACK
    cfg(0, 0, 0, 0, 0); pat(P, 8, 8'hA0); t_out(1, P, DATA0, 0);          // no space: NAK
    cfg(0, 1, 0, 0, 0); t_out(1, P, DATA0, 0);
    pat(P, 8, 8'hB0); t_out(1, P, DATA1, 1);                              // bad CRC16
    t_out(1, P, DATA1, 0);
    // interrupt endpoint is not NYET / PING capable
    if (sp == 2'b10) begin cfg(0, 1, 1, 0, 0); pat(P, 8, 8'hC0); t_out(1, P, DATA0, 0); t_ping(1); cfg(0, 1, 0, 0, 0); end
    // multi endpoint: ep1 and ep2 as interrupt IN, ep3 as interrupt OUT
    target(2, 2); qin(2, 8, 8'h20); t_in_ack(2, 1);
    target(1, 2); qin(1, 8, 8'h18); t_in_ack(1, 1);
    target(3, 2); pat(P, 8, 8'h30); t_out(3, P, DATA0, 0);
    negatives(1, 2);
    tpf <= 2'd0;
  endtask

  task automatic bulk_scen(input bit [1:0] sp);
    int m = (sp == 2'b10) ? 512 : 64;
    target(2, 1); cfg(0, 1, 0, 0, 0);
    t_in_ack(2, 1);
    qin(2, m, 8'h00); t_in_ack(2, 1);
    qin(2, m, 8'h07); t_in_ack(2, 1);
    qin(2, 10, 8'h40); t_in_ack(2, 0); t_in_ack(2, 1);
    cfg(0, 1, 0, 1, 0); t_in_ack(2, 1); cfg(0, 1, 0, 0, 0);
    pat(P, m, 8'h00);  t_out(2, P, DATA0, 0);
    pat(P, m, 8'h21);  t_out(2, P, DATA1, 0);
    t_out(2, P, DATA1, 0);                                 // duplicate
    pat(P, 1, 8'h99);  t_out(2, P, DATA0, 0);
    pat(P, m + 1, 8'h00); t_out(2, P, DATA1, 0);           // oversize
    cfg(1, 1, 0, 0, 0); qin(2, 8, 8'h22); t_in_ack(2, 1); pat(P, 8, 8'h23); t_out(2, P, DATA1, 0);
    cfg(0, 1, 0, 0, 0); ep_pay[2].delete();
    if (sp != 2'b10) begin cfg(0, 1, 1, 0, 0); pat(P, 8, 8'h26); t_out(2, P, DATA0, 0); cfg(0, 1, 0, 0, 0); end   // endpoint_nyet below HS must still give ACK
    cfg(0, 0, 0, 0, 0); pat(P, 8, 8'h24); t_out(2, P, DATA1, 0); cfg(0, 1, 0, 0, 0);
    t_out(2, P, DATA1, 0);
    if (sp == 2'b10) begin
      cfg(0, 1, 1, 0, 0);  t_out(2, P, DATA0, 0);          // NYET
      cfg(0, 0, 0, 0, 0);  t_ping(2);                      // NAK
      cfg(0, 1, 0, 0, 0);  t_ping(2);                      // ACK
      cfg(1, 1, 0, 0, 0);  t_ping(2); cfg(0, 1, 0, 0, 0); // STALL
      pat(P, 8, 8'h25);    t_out(2, P, DATA1, 0);
    end
    negatives(2, 1);
  endtask

  task automatic iso_scen(input bit [1:0] sp);
    target(3, 3); cfg(0, 1, 0, 0, 0);
    t_in_ack(3, 1);                                        // nothing -> silence
    qin(3, 100, 8'h10); t_in_ack(3, 1); t_in_ack(3, 1);
    ep_pay[3].delete(); idle(2);
    cfg(0, 1, 0, 1, 0); t_in_ack(3, 1); cfg(0, 1, 0, 0, 0);    // ZLP
    cfg(1, 1, 0, 0, 0); qin(3, 20, 8'h20); t_in_ack(3, 1); cfg(0, 1, 0, 0, 0);  // halt is ignored
    ep_pay[3].delete(); idle(2);
    pat(P, 100, 8'h30); t_out(3, P, DATA0, 0);              // no handshake
    pat(P, 0, 0);       t_out(3, P, DATA0, 0);
    pat(P, 100, 8'h30); t_out(3, P, DATA0, 1);              // bad CRC: silently dropped
    if (sp == 2'b10) begin
      pat(P, 300, 8'h01); t_out(3, P, DATA0, 0);
      tpf <= 2'd1; t_sof(10);
      qin(3, 50, 8'h40); t_in_ack(3, 1); t_in_ack(3, 1); t_sof(11); t_in_ack(3, 1); t_in_ack(3, 1);
      tpf <= 2'd2; t_sof(12);
      t_in_ack(3, 1); t_in_ack(3, 1); t_in_ack(3, 1); t_sof(13); t_in_ack(3, 1);
      tpf <= 2'd0; ep_pay[3].delete(); idle(2);
    end
    else begin
      pat(P, 200, 8'h50); t_out(3, P, DATA0, 0);
      qin(3, 200, 8'h50); t_in_ack(3, 1); ep_pay[3].delete(); idle(2);
    end
    negatives(3, 3);
  endtask

  initial begin : main
    int st;
    string k;
    bug = 0;
    if ($value$plusargs("BUG=%d", bug)) ;
    if ($value$plusargs("RDY=%d", rdy_mode)) ;
    if ($value$plusargs("PACE=%d", pace)) ;
    if ($value$plusargs("STALL=%d", stall)) ;
    if ($value$plusargs("SHORTGAP=%d", shortgap)) ;
    if ($value$plusargs("NOTAIL=%d", notail_once)) ;
    if (bug == 21) rdy_mode = 1;
    force_d = 0;
    rst_n = 0; idle(6); rst_n <= 1; idle(10);
    for (int spi = 0; spi < 3; spi++) begin
      speed <= spi[1:0]; idle(10);
      ctrl_scen(spi[1:0]);
      intr_scen(spi[1:0]);
      if (spi != 0) begin bulk_scen(spi[1:0]); iso_scen(spi[1:0]); end
      if (spi == 1) begin rdy_mode = (bug == 21) ? 1 : 1; ctrl_scen(2'b01); rdy_mode = (bug == 21) ? 1 : 0; end   // random PHY ready
      do_rst();
    end
    idle(2000);
    sb.finish();
    $display("%s", sb.summary());
    $display("RESULT bug=%0d errors=%0d warnings=%0d", bug, sb.n_err, sb.n_warn);
    if (sb.n_fail.first(k)) begin
      do $display("FAILRULE %s %0d", k, sb.n_fail[k]); while (sb.n_fail.next(k));
    end
    $finish;
  end

  initial begin
    #400ms;
    $display("TIMEOUT");
    $finish;
  end
endmodule
