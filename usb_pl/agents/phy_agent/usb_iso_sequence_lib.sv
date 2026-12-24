// ============================================================================
// usb_iso_sequence_lib.sv
// USB 2.0 isochronous endpoint host sequences (FS and HS; low speed has no isochronous).
//
// Isochronous rules (5.6, 8.5.5):  no handshake in either direction, no data toggle (FS DATA0 only), no retry,
// a damaged packet is simply lost, an endpoint cannot be halted.  HS high bandwidth: 2 or 3 transactions per
// microframe with the PID sequence of 5.9.2 (IN DATA1 DATA0 / DATA2 DATA1 DATA0, OUT MDATA DATA1 / MDATA MDATA DATA2).
// Endpoint 2 is the isochronous IN / OUT endpoint unless a sequence says otherwise.
// ============================================================================

class usb_iso_base_sequence extends usb_intr_base_sequence;
  `uvm_object_utils(usb_iso_base_sequence)
  function new(string name = "usb_iso_base_sequence");
    super.new(name);
    ep_num = 4'd2;
  endfunction

  function int unsigned iso_mps();
    return (spd() == 2'b10) ? 1024 : 1023;
  endfunction

  // IN: the DUT answers with data and the host sends no handshake
  protected task iso_in_expect(input bit [3:0] ep, input bit [7:0] pid, input byte unsigned d[], input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_in(ep, 1'b0, 1'b1, rsp, kind);
    check_data_rsp(tag, rsp, kind, pid, d);
  endtask

  // OUT: nothing may come back; record the packet as delivered when asked
  protected task iso_out_send(input bit [3:0] ep, input bit [7:0] pid, input byte unsigned d[], input bit record,
                              input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_out(ep, pid, d, 1'b0, rsp, kind);
    if (kind != RSP_NONE) `uvm_error(tag, $sformatf("isochronous OUT must not be answered, got %s", kind.name()))
    else if (record) exp_out.push_back(d);
  endtask

  protected function void iso_sweep_lengths(output int unsigned l[$]);
    int unsigned mps = iso_mps();
    l = '{1, 2, 3, 7, 8, 9, 16, 31, 32, 33, 63, 64, 65, 127, 128, 255, 256, 511, 512, 1000};
    l = l.find(x) with (x < mps);
    l.push_back(mps - 1);
    l.push_back(mps);
  endfunction
endclass

// ---- IN / OUT with a few sizes ---------------------------------------------------------------------------------------------
class iso_in_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_in_sequence)
  function new(string name = "iso_in_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned lens[$];
    byte unsigned p[];
    lens = '{1, 8, iso_mps() / 2, iso_mps() - 1, iso_mps()};
    foreach (lens[k]) begin
      usb_make_pattern(p, lens[k], 8'h10 + 8'(k));
      queue_in(ep_num, p);
      iso_in_expect(ep_num, PID_DATA0, p, $sformatf("ISO_IN len=%0d (no host handshake)", lens[k]));
    end
  endtask
endclass

class iso_out_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_out_sequence)
  function new(string name = "iso_out_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned lens[$];
    byte unsigned p[];
    lens = '{1, 8, iso_mps() / 2, iso_mps() - 1, iso_mps(), 0};
    foreach (lens[i]) begin
      usb_make_pattern(p, lens[i], 8'h90 + 8'(i));
      iso_out_send(ep_num, PID_DATA0, p, 1'b1, $sformatf("ISO_OUT len=%0d", lens[i]));
    end
  endtask
endclass

class iso_in_size_sweep_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_in_size_sweep_sequence)
  function new(string name = "iso_in_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned p[];
    iso_sweep_lengths(l);
    foreach (l[i]) begin
      usb_make_pattern(p, l[i], 8'(i * 3));
      queue_in(ep_num, p);
      iso_in_expect(ep_num, PID_DATA0, p, $sformatf("ISO_IN_SWEEP len=%0d", l[i]));
    end
  endtask
endclass

class iso_out_size_sweep_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_out_size_sweep_sequence)
  function new(string name = "iso_out_size_sweep_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned l[$];
    byte unsigned p[];
    iso_sweep_lengths(l);
    l.push_front(0);
    foreach (l[i]) begin
      usb_make_pattern(p, l[i], 8'(i * 3 + 1));
      iso_out_send(ep_num, PID_DATA0, p, 1'b1, $sformatf("ISO_OUT_SWEEP len=%0d", l[i]));
    end
  endtask
endclass

// ---- IN with nothing to send: no data (or a zero-length packet), never NAK / STALL / ACK (8.5.5) --------------
class iso_in_no_data_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_in_no_data_sequence)
  function new(string name = "iso_in_no_data_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp rsp; usb_rsp_kind_e kind;
    byte unsigned p[];
    repeat (3) begin
      host_in(ep_num, 1'b0, 1'b0, rsp, kind);
      if (kind inside {RSP_ACK, RSP_NAK, RSP_STALL, RSP_NYET})
        `uvm_error("ISO_NODATA", $sformatf("isochronous IN with no data was answered with a handshake (%s)", kind.name()))
    end
    usb_make_pattern(p, 8, 8'h5A);
    queue_in(ep_num, p);
    iso_in_expect(ep_num, PID_DATA0, p, "ISO_NODATA data after the empty polls");
  endtask
endclass

// ---- no retry: a packet is sent once, whether or not the host "received" it ---------------------------------------------
class iso_in_no_retry_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_in_no_retry_sequence)
  function new(string name = "iso_in_no_retry_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], c[];
    usb_make_pattern(a, 16, 8'h01); usb_make_pattern(b, 16, 8'h41); usb_make_pattern(c, 16, 8'h81);
    queue_in(ep_num, a); queue_in(ep_num, b); queue_in(ep_num, c);
    iso_in_expect(ep_num, PID_DATA0, a, "ISO_NORETRY first packet");
    iso_in_expect(ep_num, PID_DATA0, b, "ISO_NORETRY second packet (a is never repeated)");
    iso_in_expect(ep_num, PID_DATA0, c, "ISO_NORETRY third packet");
  endtask
endclass

// ---- damaged OUT packets are lost silently: bad CRC16, bad PID check, truncated, PHY error flag ----------------
class iso_out_error_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_out_error_sequence)
  function new(string name = "iso_out_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned g[], b[];
    usb_make_pattern(g, 32, 8'h10);
    usb_make_pattern(b, 32, 8'h70);
    iso_out_send(ep_num, PID_DATA0, g, 1'b1, "ISO_ERR good packet");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, b, 16'h0001);
    expect_silence("ISO_ERR bad CRC16: no response, packet lost");
    iso_out_send(ep_num, PID_DATA0, g, 1'b1, "ISO_ERR good packet after the bad CRC16");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, b, 16'h0000, 8'h10);
    expect_silence("ISO_ERR bad PID check: ignored");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, b, 16'h0000, 8'h00, 6);
    expect_silence("ISO_ERR truncated packet: ignored");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, b, 16'h0000, 8'h00, 0, 4, 4'b1000);
    expect_silence("ISO_ERR PHY error flag in the packet: ignored");
    iso_out_send(ep_num, PID_DATA0, g, 1'b1, "ISO_ERR good packet at the end");
  endtask
endclass

// ---- more than MPS bytes: not delivered ------------------------------------------------------------------------------------------
class iso_out_oversize_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_out_oversize_sequence)
  function new(string name = "iso_out_oversize_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned g[], big[];
    usb_make_pattern(g, 16, 8'h10);
    usb_make_pattern(big, iso_mps() + 1, 8'h00);
    iso_out_send(ep_num, PID_DATA0, g, 1'b1, "ISO_OVERSIZE good packet");
    iso_out_send(ep_num, PID_DATA0, big, 1'b0, "ISO_OVERSIZE packet of MPS+1 bytes (not delivered)");
    iso_out_send(ep_num, PID_DATA0, g, 1'b1, "ISO_OVERSIZE good packet after the long one");
  endtask
endclass

// ---- HS high bandwidth, IN: 2 transactions DATA1 DATA0, 3 transactions DATA2 DATA1 DATA0 (5.9.2) ------------------
// The test configures the endpoint with configure_hs_periodic(.., EP_ISO, mps, hb_trans) and sets trans_per_frame.
class iso_hs_high_bandwidth_in_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_hs_high_bandwidth_in_sequence)
  int unsigned hb_trans    = 2;
  int unsigned microframes = 3;
  function new(string name = "iso_hs_high_bandwidth_in_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf = 11'd8;
    int unsigned cnt = 0;
    if (spd() != 2'b10) begin
      `uvm_info("ISO_HB", "high bandwidth isochronous exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    for (int unsigned m = 0; m < microframes; m++) begin
      real t_mf = $realtime / 1ns;
      bit [7:0] pids[3];
      send_sof_packet(mf); mf++;
      case (hb_trans)
        2: begin pids[0] = PID_DATA1; pids[1] = PID_DATA0; end
        default: begin pids[0] = PID_DATA2; pids[1] = PID_DATA1; pids[2] = PID_DATA0; end
      endcase
      for (int unsigned k = 0; k < hb_trans; k++) begin
        usb_make_pattern(p, 64 + 16 * k, 8'h10 * cnt);
        queue_in(ep_num, p);
        iso_in_expect(ep_num, pids[k], p, $sformatf("ISO_HB_IN mf%0d trans%0d", m, k));
        cnt++;
      end
      idle_until(t_mf, frame_clks);
    end
  endtask
endclass

// ---- HS high bandwidth, OUT: 2 transactions MDATA DATA1, 3 transactions MDATA MDATA DATA2 ----------------------
class iso_hs_high_bandwidth_out_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_hs_high_bandwidth_out_sequence)
  int unsigned hb_trans    = 2;
  int unsigned microframes = 3;
  function new(string name = "iso_hs_high_bandwidth_out_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [10:0] mf = 11'd16;
    int unsigned cnt = 0;
    if (spd() != 2'b10) begin
      `uvm_info("ISO_HB", "high bandwidth isochronous exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    for (int unsigned m = 0; m < microframes; m++) begin
      real t_mf = $realtime / 1ns;
      bit [7:0] pids[3];
      send_sof_packet(mf); mf++;
      case (hb_trans)
        2: begin pids[0] = PID_MDATA; pids[1] = PID_DATA1; end
        default: begin pids[0] = PID_MDATA; pids[1] = PID_MDATA; pids[2] = PID_DATA2; end
      endcase
      for (int unsigned k = 0; k < hb_trans; k++) begin
        usb_make_pattern(p, 64 + 16 * k, 8'h20 * cnt);
        iso_out_send(ep_num, pids[k], p, 1'b1, $sformatf("ISO_HB_OUT mf%0d trans%0d", m, k));
        cnt++;
      end
      idle_until(t_mf, frame_clks);
    end
  endtask
endclass

// ---- several isochronous endpoints with SOFs: EP2 IN, EP3 IN, EP4 OUT, EP5 OUT ----------------------------------
class iso_multi_endpoint_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_multi_endpoint_sequence)
  function new(string name = "iso_multi_endpoint_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], b[], o[];
    bit [10:0] frame = 11'd300;
    for (int i = 0; i < 4; i++) begin
      send_sof_packet(frame); frame++;
      usb_make_pattern(a, 20 + i, 8'h10 + 8'(i)); usb_make_pattern(b, 30 + i, 8'h50 + 8'(i));
      queue_in(4'd2, a); queue_in(4'd3, b);
      iso_in_expect(4'd2, PID_DATA0, a, $sformatf("ISO_MULTI ep2 IN %0d", i));
      iso_in_expect(4'd3, PID_DATA0, b, $sformatf("ISO_MULTI ep3 IN %0d", i));
      usb_make_pattern(o, 24 + i, 8'h90 + 8'(i));
      iso_out_send(4'd4, PID_DATA0, o, 1'b1, $sformatf("ISO_MULTI ep4 OUT %0d", i));
      usb_make_pattern(o, 12 + i, 8'hB0 + 8'(i));
      iso_out_send(4'd5, PID_DATA0, o, 1'b1, $sformatf("ISO_MULTI ep5 OUT %0d", i));
    end
  endtask
endclass

// ---- one IN and one OUT per (micro)frame, frames paced like a real bus (8.4.3.1) ---------------------------------
class iso_sof_frame_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_sof_frame_sequence)
  int unsigned n_frames = 4;
  function new(string name = "iso_sof_frame_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], o[];
    bit [10:0] frame = 11'd2046;                          // the frame number wraps 2047 -> 0
    int unsigned idle = frame_clks;
    void'($value$plusargs("FRAME_CLKS=%d", idle));
    for (int unsigned f = 0; f < n_frames; f++) begin
      real t_frame = $realtime / 1ns;
      send_sof_packet(frame); frame++;
      usb_make_pattern(a, 40, 8'h10 + 8'(f));
      queue_in(ep_num, a);
      iso_in_expect(ep_num, PID_DATA0, a, $sformatf("ISO_FRAME %0d IN", f));
      usb_make_pattern(o, 40, 8'h80 + 8'(f));
      iso_out_send(ep_num, PID_DATA0, o, 1'b1, $sformatf("ISO_FRAME %0d OUT", f));
      idle_until(t_frame, idle);
    end
  endtask
endclass

// ---- wrong address / unconfigured endpoint ---------------------------------------------------------------------------------------
class iso_wrong_address_endpoint_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_wrong_address_endpoint_sequence)
  function new(string name = "iso_wrong_address_endpoint_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    bit [6:0] bad = dev_addr + 7'd1;
    usb_make_pattern(p, 16, 8'hF1);
    queue_in(ep_num, p);
    send_token_packet(PID_IN, bad, ep_num);
    expect_silence("ISO wrong address IN");
    send_token_packet(PID_OUT, bad, ep_num);
    send_data_packet(PID_DATA0, p);
    expect_silence("ISO wrong address OUT");
    send_token_packet(PID_IN, dev_addr, 4'd9);
    expect_silence("ISO unconfigured endpoint IN");
    send_token_packet(PID_OUT, dev_addr, 4'd9);
    send_data_packet(PID_DATA0, p);
    expect_silence("ISO unconfigured endpoint OUT");
    iso_in_expect(ep_num, PID_DATA0, p, "ISO correct token after the wrong ones");
    iso_out_send(ep_num, PID_DATA0, p, 1'b1, "ISO OUT after the wrong ones");
  endtask
endclass

class iso_token_crc5_error_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_token_crc5_error_sequence)
  function new(string name = "iso_token_crc5_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    usb_make_pattern(p, 16, 8'h2A);
    queue_in(ep_num, p);
    send_token_packet_ex(PID_IN, dev_addr, ep_num, 5'h01);
    expect_silence("ISO IN token with bad CRC5");
    send_token_packet_ex(PID_OUT, dev_addr, ep_num, 5'h08);
    send_data_packet(PID_DATA0, p);
    expect_silence("ISO OUT token with bad CRC5 + DATA0");
    iso_in_expect(ep_num, PID_DATA0, p, "ISO valid IN after bad tokens");
    iso_out_send(ep_num, PID_DATA0, p, 1'b1, "ISO valid OUT after bad tokens");
  endtask
endclass

// ---- an isochronous endpoint never answers STALL, even with endpoint_stalled high (5.6, 8.5.5) ---------------------------
class iso_halt_ignored_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_halt_ignored_sequence)
  function new(string name = "iso_halt_ignored_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[];
    if (tgt == null) begin `uvm_error("ISO_HALT", "tgt bridge not set"); return; end
    usb_make_pattern(p, 16, 8'hE1);
    tgt.host_halt(ep_num, 1'b1, 1'b1);
    tgt.host_halt(ep_num, 1'b0, 1'b1);
    queue_in(ep_num, p);
    iso_in_expect(ep_num, PID_DATA0, p, "ISO_HALT IN with the endpoint halted");
    iso_out_send(ep_num, PID_DATA0, p, 1'b1, "ISO_HALT OUT with the endpoint halted");
    tgt.host_halt(ep_num, 1'b1, 1'b0);
    tgt.host_halt(ep_num, 1'b0, 1'b0);
  endtask
endclass

// ---- reset: an OUT packet cut by reset is gone, traffic resumes ------------------------------------------------------------
class iso_reset_mid_transfer_sequence extends usb_iso_base_sequence;
  `uvm_object_utils(iso_reset_mid_transfer_sequence)
  function new(string name = "iso_reset_mid_transfer_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned a[], o[];
    usb_make_pattern(a, 24, 8'h01);
    usb_make_pattern(o, 24, 8'h02);
    queue_in(ep_num, a);
    iso_in_expect(ep_num, PID_DATA0, a, "ISO_RST IN before reset");
    iso_out_send(ep_num, PID_DATA0, o, 1'b1, "ISO_RST OUT before reset");
    send_token_packet(PID_OUT, dev_addr, ep_num);
    send_data_packet_ex(PID_DATA0, o, 16'h0000, 8'h00, 5);
    pulse_reset();
    flush_responses();
    exp_out.delete();
    queue_in(ep_num, a);
    iso_in_expect(ep_num, PID_DATA0, a, "ISO_RST IN after reset");
    iso_out_send(ep_num, PID_DATA0, o, 1'b1, "ISO_RST OUT after reset");
  endtask
endclass
