// ============================================================================
// usb_proto_sequence_lib.sv
// Protocol-layer sequences that do not belong to one transfer type: packet formats and PID rules (8.3),
// SOF (8.4.3), addressing (8.3.2.1), what the device must ignore (8.3.5), all four transfer types on one bus,
// response time on every kind of answer (7.1.18) and constrained-random traffic.
//
// Endpoint map used by every test in this file (usb_proto_seq_test in usb_pl_proto_tests.sv):
//   EP0 control   EP1 bulk (interrupt at LS)   EP2 isochronous (not at LS)   EP3 interrupt   -- IN and OUT each
// ============================================================================

class usb_proto_base_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(usb_proto_base_sequence)
  function new(string name = "usb_proto_base_sequence");
    super.new(name);
    ep_num = 4'd1;
  endfunction

  function bit has_iso();
    return (spd() != 2'b00);
  endfunction

  // short pattern that fits every endpoint of the map
  protected function void pat(output byte unsigned d[], input int unsigned n, input byte unsigned base);
    int unsigned m = (n < 8) ? n : 8;
    usb_make_pattern(d, m, base);
  endfunction

  // raw packet from bytes
  protected task send_raw(input byte unsigned b[$]);
    byte unsigned a[];
    a = b;
    send_packet_bytes(a);
  endtask

  protected function byte unsigned pid_byte(input bit [3:0] pid4);
    return {~pid4, pid4};
  endfunction

  // IN poll that has to be answered with NAK, used to show the device is still alive and in the same state
  protected task alive_check(input string tag);
    poll_expect_nak(4'd1, tag);
  endtask
endclass

// ---- SOF: frame number sequence, wrap, microframes (8.4.3.1) -------------------------------------------------------------
// SOF is never answered and never changes an endpoint; at HS the frame number stays the same for 8 microframes.
class proto_sof_frames_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_sof_frames_sequence)
  function new(string name = "proto_sof_frames_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] list[$] = '{0, 1, 2, 3, 255, 256, 1023, 1024, 2046, 2047, 0, 1};
    foreach (list[i]) begin
      int unsigned reps = (spd() == 2'b10) ? 8 : 1;        // 8 microframes carry the same frame number
      repeat (reps) begin
        send_sof_packet(list[i]);
        expect_silence($sformatf("PROTO_SOF frame %0d is not answered", list[i]), 40);
      end
    end
    pat(p, 8, 8'h31);
    queue_in(4'd1, p);
    poll_expect_data(4'd1, PID_DATA0, p, 1'b1, "PROTO_SOF IN after the SOF train");
    alive_check("PROTO_SOF endpoint state untouched by SOF");
  endtask
endclass

// ---- damaged SOF packets are ignored (8.3.5) -----------------------------------------------------------------------------------
class proto_sof_error_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_sof_error_sequence)
  function new(string name = "proto_sof_error_sequence"); super.new(name); endfunction
  virtual task body();
    bit [10:0] f = 11'h2A5;
    bit [4:0] crc = calc_crc5(f);
    send_raw('{PID_SOF, f[7:0], {crc ^ 5'h01, f[10:8]}});
    expect_silence("PROTO_SOF_ERR bad CRC5", 40);
    send_raw('{PID_SOF ^ 8'h10, f[7:0], {crc, f[10:8]}});
    expect_silence("PROTO_SOF_ERR bad PID check", 40);
    send_raw('{PID_SOF, f[7:0], {crc, f[10:8]}, 8'h00});
    expect_silence("PROTO_SOF_ERR four bytes instead of three", 40);
    send_packet_bytes('{PID_SOF, f[7:0], {crc, f[10:8]}}, 2);
    expect_silence("PROTO_SOF_ERR truncated after two bytes", 40);
    send_packet_bytes('{PID_SOF, f[7:0], {crc, f[10:8]}}, 0, 1, 4'b0100);
    expect_silence("PROTO_SOF_ERR PHY error flag", 40);
    send_sof_packet(f);
    alive_check("PROTO_SOF_ERR device alive");
  endtask
endclass

// ---- SOF between the OUT token and its DATA: the DATA belongs to no transaction (8.4.3, 8.3.5) -------------------------
class proto_sof_mid_transaction_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_sof_mid_transaction_sequence)
  function new(string name = "proto_sof_mid_transaction_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[], q[];
    pat(p, 8, 8'h21); pat(q, 8, 8'h61);
    send_token_packet(PID_OUT, dev_addr, 4'd1);
    send_sof_packet(11'd77);
    if (tgt != null) tgt.host_corrupt_data();             // the endpoint model must not count this DATA
    send_data_packet(PID_DATA0, p);
    expect_silence("PROTO_SOF_MID DATA after SOF has no token: ignored", 0);
    out_expect_ack(4'd1, PID_DATA0, q, "PROTO_SOF_MID next OUT is DATA0 again");
    queue_in(4'd1, p);
    send_token_packet(PID_IN, dev_addr, 4'd1);            // IN data is sent, SOF arrives instead of the ACK
    begin
      phy_rsp rsp; bit got;
      get_device_response(rsp, got);
    end
    send_sof_packet(11'd78);
    poll_expect_data(4'd1, PID_DATA0, p, 1'b1, "PROTO_SOF_MID same IN data again (never ACKed)");
  endtask
endclass

// ---- address filtering: tokens to every one of the 128 addresses (8.3.2.1) ---------------------------------------------------
class proto_address_sweep_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_address_sweep_sequence)
  function new(string name = "proto_address_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    pat(p, 8, 8'h41);
    for (int a = 0; a < 128; a++) begin
      if (a == dev_addr) begin
        queue_in(4'd1, p);
        poll_expect_data(4'd1, PID_DATA0, p, 1'b1, "PROTO_ADDR own address");
        continue;
      end
      send_token_packet(PID_IN, 7'(a), 4'd1);
      expect_silence($sformatf("PROTO_ADDR IN to address %0d is ignored", a));
    end
    for (int b = 0; b < 7; b++) begin                      // OUT + DATA to addresses that differ from ours in one bit
      bit [6:0] a = dev_addr ^ (7'd1 << b);
      send_token_packet(PID_OUT, a, 4'd1);
      send_data_packet(PID_DATA0, p);
      expect_silence($sformatf("PROTO_ADDR OUT+DATA to address %0d is ignored", a));
    end
    out_expect_ack(4'd1, PID_DATA0, p, "PROTO_ADDR OUT to the own address after all of them");
  endtask
endclass

// ---- every endpoint number 0..15, IN and OUT (8.3.2.2) -----------------------------------------------------------------------
// configured: EP1, EP2 (not LS), EP3.  Everything else is disabled and must stay silent.
class proto_endpoint_sweep_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_endpoint_sweep_sequence)
  function new(string name = "proto_endpoint_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    for (int e = 1; e <= 15; e++) begin
      bit cfg = (e == 1) || (e == 3) || (e == 2 && has_iso());
      pat(p, 8, 8'(e * 16));
      if (cfg) begin
        queue_in(4'(e), p);
        if (e == 2) begin
          phy_rsp rsp; usb_rsp_kind_e k;
          host_in(4'(e), 1'b0, 1'b1, rsp, k);
          check_data_rsp("PROTO_EP2 iso IN", rsp, k, PID_DATA0, p);
          host_out(4'(e), PID_DATA0, p, 1'b0, rsp, k);
          if (k != RSP_NONE) `uvm_error("PROTO_EP2", "iso OUT answered")
          else exp_out.push_back(p);
        end
        else begin
          poll_expect_data(4'(e), PID_DATA0, p, 1'b1, $sformatf("PROTO_EP ep%0d IN", e));
          out_expect_ack(4'(e), PID_DATA0, p, $sformatf("PROTO_EP ep%0d OUT", e));
        end
      end
      else begin
        send_token_packet(PID_IN, dev_addr, 4'(e));
        expect_silence($sformatf("PROTO_EP ep%0d disabled IN", e));
        send_token_packet(PID_OUT, dev_addr, 4'(e));
        send_data_packet(PID_DATA0, p);
        expect_silence($sformatf("PROTO_EP ep%0d disabled OUT", e));
      end
    end
  endtask
endclass

// ---- PID encodings (8.3.1): reserved, SPLIT, PRE/ERR and damaged PID check fields are ignored --------------------
class proto_pid_sweep_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_pid_sweep_sequence)
  function new(string name = "proto_pid_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] td = {4'd1, dev_addr};
    bit [4:0] c5 = calc_crc5(td);
    bit [7:0] flips[5] = '{8'h10, 8'h20, 8'h40, 8'h80, 8'hF0};
    pat(p, 8, 8'h55);
    // reserved / hub-only PIDs, token shaped and handshake shaped
    begin
      bit [3:0] res[3] = '{4'h0, 4'h8, 4'hC};
      foreach (res[i]) begin
        send_raw('{pid_byte(res[i]), {1'b1, dev_addr}, {c5, 3'd0}});
        expect_silence($sformatf("PROTO_PID reserved %h as a token", res[i]));
        send_raw('{pid_byte(res[i])});
        expect_silence($sformatf("PROTO_PID reserved %h as a handshake", res[i]));
      end
    end
    // good PID value, damaged check field
    foreach (flips[i]) begin
      send_token_packet_ex(PID_IN, dev_addr, 4'd1, 5'h00, flips[i]);
      expect_silence($sformatf("PROTO_PID IN with PID check xor %h", flips[i]));
      send_token_packet_ex(PID_OUT, dev_addr, 4'd1, 5'h00, flips[i]);
      send_data_packet(PID_DATA0, p);
      expect_silence($sformatf("PROTO_PID OUT with PID check xor %h", flips[i]));
      send_token_packet(PID_OUT, dev_addr, 4'd1);
      send_data_packet_ex(PID_DATA0, p, 16'h0, flips[i]);
      expect_silence($sformatf("PROTO_PID DATA0 with PID check xor %h", flips[i]));
      send_raw('{PID_ACK ^ flips[i]});
      expect_silence($sformatf("PROTO_PID ACK with PID check xor %h", flips[i]));
    end
    out_expect_ack(4'd1, PID_DATA0, p, "PROTO_PID valid OUT afterwards (DATA0, nothing was accepted before)");
    alive_check("PROTO_PID device alive");
  endtask
endclass

// ---- handshakes the host sends with nothing outstanding are ignored ---------------------------------------------------------
class proto_stray_handshake_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_stray_handshake_sequence)
  function new(string name = "proto_stray_handshake_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [7:0] hs[4] = '{PID_ACK, PID_NAK, PID_STALL, 8'h96};
    pat(p, 8, 8'h33);
    foreach (hs[i]) begin
      send_handshake_packet(hs[i]);
      expect_silence($sformatf("PROTO_STRAY handshake %02h", hs[i]));
    end
    queue_in(4'd1, p);
    poll_expect_data(4'd1, PID_DATA0, p, 1'b1, "PROTO_STRAY IN after the stray handshakes");
    alive_check("PROTO_STRAY idle");
  endtask
endclass

// ---- DATA packets without a token are ignored (8.4.4) ---------------------------------------------------------------------------
class proto_data_no_token_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_data_no_token_sequence)
  function new(string name = "proto_data_no_token_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[], z[];
    bit [7:0] pids[4] = '{PID_DATA0, PID_DATA1, PID_DATA2, PID_MDATA};
    pat(p, 8, 8'h77);
    z = new[0];
    alive_check("PROTO_NOTOK IN token first (the last token is an IN)");
    foreach (pids[i]) begin
      if (tgt != null) tgt.host_corrupt_data();
      send_data_packet(pids[i], p);
      expect_silence($sformatf("PROTO_NOTOK DATA PID %02h without a token", pids[i]));
      if (tgt != null) tgt.host_corrupt_data();
      send_data_packet(pids[i], z);
      expect_silence($sformatf("PROTO_NOTOK zero-length DATA PID %02h without a token", pids[i]));
    end
    out_expect_ack(4'd1, PID_DATA0, p, "PROTO_NOTOK OUT afterwards, DATA0 accepted");
  endtask
endclass

// ---- packet lengths: tokens must be 3 bytes, DATA at least 3 (PID + CRC16) (8.3.5) ---------------------------------------
class proto_packet_shape_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_packet_shape_sequence)
  function new(string name = "proto_packet_shape_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] td = {4'd1, dev_addr};
    bit [4:0] c5 = calc_crc5(td);
    byte unsigned in_tok[$]  = '{PID_IN,  {1'b1, dev_addr}, {c5, 3'd0}};
    byte unsigned out_tok[$] = '{PID_OUT, {1'b1, dev_addr}, {c5, 3'd0}};
    pat(p, 8, 8'h99);
    queue_in(4'd1, p);
    send_packet_bytes('{PID_IN}); expect_silence("PROTO_SHAPE IN token of one byte");
    send_packet_bytes('{PID_IN, {1'b1, dev_addr}}); expect_silence("PROTO_SHAPE IN token of two bytes");
    in_tok.push_back(8'h00);
    begin byte unsigned a[] = in_tok; send_packet_bytes(a); end
    expect_silence("PROTO_SHAPE IN token of four bytes");
    send_packet_bytes('{PID_OUT, {1'b1, dev_addr}});
    if (tgt != null) tgt.host_corrupt_data();
    send_data_packet(PID_DATA0, p);
    expect_silence("PROTO_SHAPE OUT token of two bytes + DATA");
    out_tok.push_back(8'h00);
    begin byte unsigned a[] = out_tok; send_packet_bytes(a); end
    if (tgt != null) tgt.host_corrupt_data();
    send_data_packet(PID_DATA0, p);
    expect_silence("PROTO_SHAPE OUT token of four bytes + DATA");
    send_token_packet(PID_OUT, dev_addr, 4'd1);
    if (tgt != null) tgt.host_corrupt_data();
    send_packet_bytes('{PID_DATA0});
    expect_silence("PROTO_SHAPE DATA of one byte (PID only)");
    send_token_packet(PID_OUT, dev_addr, 4'd1);
    if (tgt != null) tgt.host_corrupt_data();
    send_packet_bytes('{PID_DATA0, 8'h12});
    expect_silence("PROTO_SHAPE DATA of two bytes (PID + one CRC byte)");
    send_packet_bytes('{PID_ACK, 8'h00});
    expect_silence("PROTO_SHAPE handshake of two bytes");
    poll_expect_data(4'd1, PID_DATA0, p, 1'b1, "PROTO_SHAPE valid IN afterwards");
    out_expect_ack(4'd1, PID_DATA0, p, "PROTO_SHAPE valid OUT afterwards");
  endtask
endclass

// ---- all transfer types on one bus, SOF-framed (5.5 - 5.8) ---------------------------------------------------------------------
class proto_mixed_types_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_mixed_types_sequence)
  function new(string name = "proto_mixed_types_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], c[], o1[], o3[];
    phy_rsp rsp; usb_rsp_kind_e k;
    bit t1 = 0, t3 = 0, o1t = 0, o3t = 0;
    bit [10:0] frame = 11'd500;
    for (int i = 0; i < 5; i++) begin
      if (spd() != 2'b00) begin send_sof_packet(frame); frame++; end
      pat(a, 8, 8'h10 + 8'(i)); pat(b, 8, 8'h50 + 8'(i)); pat(c, 8, 8'h90 + 8'(i));
      pat(o1, 8, 8'hA0 + 8'(i)); pat(o3, 8, 8'hC0 + 8'(i));
      queue_in(4'd1, a); queue_in(4'd3, c);
      poll_expect_data(4'd1, pid_of_toggle(t1), a, 1'b1, $sformatf("PROTO_MIX bulk IN %0d", i));   t1 = ~t1;
      out_expect_ack(4'd3, pid_of_toggle(o3t), o3, $sformatf("PROTO_MIX interrupt OUT %0d", i));    o3t = ~o3t;
      if (has_iso()) begin
        queue_in(4'd2, b);
        host_in(4'd2, 1'b0, 1'b1, rsp, k);
        check_data_rsp("PROTO_MIX isochronous IN", rsp, k, PID_DATA0, b);
        host_out(4'd2, PID_DATA0, o1, 1'b0, rsp, k);
        if (k != RSP_NONE) `uvm_error("PROTO_MIX", "isochronous OUT answered")
        else exp_out.push_back(o1);
      end
      poll_expect_data(4'd3, pid_of_toggle(t3), c, 1'b1, $sformatf("PROTO_MIX interrupt IN %0d", i)); t3 = ~t3;
      out_expect_ack(4'd1, pid_of_toggle(o1t), o1, $sformatf("PROTO_MIX bulk OUT %0d", i));         o1t = ~o1t;
      poll_expect_nak(4'd1, $sformatf("PROTO_MIX bulk IN idle %0d", i));
      poll_expect_nak(4'd3, $sformatf("PROTO_MIX interrupt IN idle %0d", i));
    end
  endtask
endclass

// ---- response time of every kind of answer, three host gaps (7.1.18) ----------------------------------------------------------
class proto_response_turnaround_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_response_turnaround_sequence)
  function new(string name = "proto_response_turnaround_sequence"); super.new(name); endfunction
  bit t1, o1, t3;                                         // toggles of EP1 IN / EP1 OUT / EP3 IN, kept over the three passes
  protected task one_pass();
    byte unsigned p[], o[];
    usb_rsp_kind_e k;
    pat(p, 8, 8'h12); pat(o, 8, 8'h34);
    poll_expect_nak(4'd1, "PROTO_TA NAK");
    queue_in(4'd1, p);
    poll_expect_data(4'd1, pid_of_toggle(t1), p, 1'b1, "PROTO_TA DATA");  t1 = ~t1;
    out_expect_ack(4'd1, pid_of_toggle(o1), o, "PROTO_TA ACK");           o1 = ~o1;
    queue_in(4'd3, p);
    poll_expect_data(4'd3, pid_of_toggle(t3), p, 1'b1, "PROTO_TA interrupt DATA");  t3 = ~t3;
    if (has_iso()) begin
      phy_rsp rsp;
      queue_in(4'd2, p);
      host_in(4'd2, 1'b0, 1'b1, rsp, k);
    end
    if (tgt != null) begin
      tgt.host_halt(4'd3, 1'b1, 1'b1); tgt.host_halt(4'd3, 1'b0, 1'b1);
      poll_expect_stall(4'd3, "PROTO_TA STALL IN");
      out_expect_stall(4'd3, o, "PROTO_TA STALL OUT");
      tgt.host_halt(4'd3, 1'b1, 1'b0); tgt.host_halt(4'd3, 1'b0, 1'b0);
      t3 = 0;                                          // ClearFeature(ENDPOINT_HALT) restarts the toggle at DATA0
    end
    if (spd() == 2'b10) begin
      send_token_packet(PID_PING, dev_addr, 4'd1);
      begin phy_rsp rsp; bit got; get_device_response(rsp, got); end
    end
  endtask
  virtual task body();
    fork : ta_proto
      turnaround_watcher();
    join_none
    ta_check_en = 1;
    for (int i = 0; i < 3; i++) begin
      gap_mode = (i == 0) ? GAP_TYP : (i == 1) ? GAP_MIN : GAP_MAX;
      timing_init();
      one_pass();
      if (tgt != null) begin tgt.host_drain_out(4'd1); tgt.host_drain_out(4'd3); end
    end
    ta_check_en = 0;
    disable ta_proto;
  endtask
endclass

// ---- constrained-random traffic over all endpoints; the scoreboard is the checker -------------------------------------
// +PL_TXN=<n> transactions (default 300).  Mix: IN (ACKed or not), OUT with right and wrong toggle, SOF, PING (HS),
// damaged tokens, tokens for other addresses, halt / unhalt of EP1 and EP3, idle gaps.  The seed is the run seed.
class proto_random_mix_sequence extends usb_proto_base_sequence;
  `uvm_object_utils(proto_random_mix_sequence)
  int unsigned n_txn = 300;
  function new(string name = "proto_random_mix_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned eps[$];
    int unsigned queued[16];
    bit halted[16];
    bit [10:0] frame = 11'd0;
    byte unsigned d[];
    phy_rsp rsp; usb_rsp_kind_e k; bit got;
    int unsigned maxlen = (spd() == 2'b00) ? 8 : 24;
    void'($value$plusargs("PL_TXN=%d", n_txn));
    eps = '{1, 3};
    if (has_iso()) eps.push_back(2);
    for (int unsigned i = 0; i < n_txn; i++) begin
      int unsigned op = $urandom_range(99, 0);
      int unsigned ep = eps[$urandom_range(eps.size() - 1, 0)];
      bit iso = (ep == 2);
      int unsigned len = $urandom_range(iso ? 64 : maxlen, 0);
      if (op < 30) begin                                                   // IN
        if ($urandom_range(2, 0) != 0 && !halted[ep]) begin
          usb_make_pattern(d, (len == 0) ? 1 : len, 8'($urandom()));
          queue_in(4'(ep), d); queued[ep]++;
        end
        host_in(4'(ep), ($urandom_range(7, 0) != 0), !(iso && queued[ep] == 0), rsp, k);
        if (iso && queued[ep] != 0) queued[ep]--;
      end
      else if (op < 62) begin                                              // OUT
        usb_make_pattern(d, len, 8'($urandom()));
        host_out(4'(ep), iso ? PID_DATA0 : (($urandom_range(5, 0) == 0) ? PID_DATA1 : PID_DATA0), d, !iso, rsp, k);
      end
      else if (op < 72) begin
        if (spd() != 2'b00) begin send_sof_packet(frame); frame++; end
      end
      else if (op < 80) begin
        if (spd() == 2'b10 && ep == 1) begin
          send_token_packet(PID_PING, dev_addr, 4'd1);
          get_device_response(rsp, got);
        end
      end
      else if (op < 86) begin
        send_token_packet_ex(($urandom_range(1, 0) ? PID_IN : PID_OUT), dev_addr, 4'(ep), 5'($urandom_range(31, 1)));
        if ($urandom_range(1, 0)) begin usb_make_pattern(d, 4, 8'h5A); send_data_packet(PID_DATA0, d); end
        expect_silence("PROTO_RANDOM bad token");
      end
      else if (op < 91) begin
        send_token_packet(PID_IN, dev_addr ^ 7'($urandom_range(127, 1)), 4'(ep));
        expect_silence("PROTO_RANDOM other address");
      end
      else if (op < 96) begin
        if (tgt != null && !iso) begin
          halted[ep] = ~halted[ep];
          tgt.host_halt(4'(ep), 1'b1, halted[ep]);
          tgt.host_halt(4'(ep), 1'b0, halted[ep]);
        end
      end
      else send_idle($urandom_range(200, 10));
    end
    for (int e = 1; e <= 3; e++) if (halted[e]) begin tgt.host_halt(4'(e), 1'b1, 1'b0); tgt.host_halt(4'(e), 1'b0, 1'b0); end
  endtask
endclass
