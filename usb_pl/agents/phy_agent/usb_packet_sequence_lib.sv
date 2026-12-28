class phy_sequence extends uvm_sequence #(phy_tx);

  `uvm_object_utils(phy_sequence)

  function new(string name = "phy_sequence");
    super.new(name);
  endfunction

  virtual task body();

    phy_tx req;

    `uvm_info(get_type_name(),
              "Starting basic PHY sequence",
              UVM_MEDIUM)

    // Create PHY sequence item
    req = phy_tx::type_id::create("req");

    // Request a sequence item from the sequencer
    start_item(req);

    // Randomize the PHY item
    if (!req.randomize()) begin
      `uvm_fatal("PHY_SEQ",
                 "PHY sequence item randomization failed")
    end

    // Send the item to the driver
    finish_item(req);

    `uvm_info(get_type_name(),
              "Basic PHY sequence completed",
              UVM_MEDIUM)

  endtask

endclass


/*
    USB 2.0 DEVICE-SIDE PROTOCOL LAYER TESTBENCH
    Reviewed host packet sequences
    ===============================================

    Review scope
    ------------
    This revision keeps the existing byte-level PHY interface assumptions:
    - rx_byte carries one byte per valid cycle.
    - rx_sop is asserted with the PID byte.
    - rx_eop is asserted with the final byte of a packet; rx_active then stays
      high for rx_active_tail_cycles (default 1) more clock(s) with no valid byte.
    - SYNC and bit-level NRZI/stuffing are outside this byte-level BFM.
    - The PHY driver must drive the item fields for the intended cycle and return
      to idle between packets.

    These files generate host-to-device traffic. They do not yet implement a
    complete host/device response handshake monitor. In particular, an IN
    sequence only sends the IN token, and an OUT/SETUP sequence only sends the
    host's token and DATA packet.

    Important corrections made:
    1. The transaction sequence now selects ONE packet/transaction operation.
       It no longer blindly performs SETUP, OUT, IN, PING, and SOF one after
       another. Those operations are not one valid USB control-transfer flow.
    2. PING is not run automatically. The caller must select it only for a
       supported High-Speed OUT endpoint.
    3. Host ACK remains a separate operation. Start it only after the host
       monitor confirms a valid DATA packet from the device.
    4. SETUP defaults to GET_DESCRIPTOR but no longer overwrites user-provided
       address/payload fields every time body() runs.
    5. OUT payload permits a zero-length packet. The 64-byte cap was removed
       from the generic packet sequence; endpoint maximum packet size must be
       configured/checked by the test or endpoint model.
    6. The OUT data PID is constrained to DATA0 or DATA1 for this basic sequence.
       DATA toggle management belongs in the transaction/endpoint model.
    7. Removed the ineffective PING p_sequencer null check. It did not check
       bus speed.

    NOTE:
    The source is a code review/revision, not a simulator compile result.
    Confirm the exact PHY timing and signal contract against your RTL and driver.

*/
//------------------------------------------------------------
//FILE: usb_packet_sequence.sv
//------------------------------------------------------------

//------------------------------------------------------------
// Hook that lets a host sequence tell the endpoint model which token
// is about to be sent (ADDR, ENDP, PID nibble).  The test creates one
// object that extends this class and forwards the call to ep_model.
// Keeping it abstract means the sequence package does not depend on
// the endpoint-agent package.
//------------------------------------------------------------
virtual class usb_tgt_listener;
  // Called before every SETUP / IN / OUT / PING token is sent.
  pure virtual function void host_token(bit [6:0] addr, bit [3:0] ep, bit [3:0] pid);

  // Optional services the sequences may request from the endpoint model.
  // Empty by default; the test bridge overrides what it supports.
  virtual function void host_in_data(bit [3:0] ep, byte unsigned data[]);
  endfunction
  virtual function void host_halt(bit [3:0] ep, bit is_in, bit halt);
  endfunction
  virtual function void host_drain_out(bit [3:0] ep);
  endfunction
  // Reset request: level 0 forces rst_n low, level 1 gives control back to the testbench.
  // rst_n is a net in phy_if, so a sequence cannot drive it; the test does it.
  virtual function void host_rst(bit level);
  endfunction
  // The DATA packet that follows is sent corrupted on purpose (bad CRC16 / PID check / cut short /
  // PHY error flag). The DUT still pulses its PID-decoded output for it, so the endpoint model needs
  // to be told that the packet must not be accepted.
  virtual function void host_corrupt_data();
  endfunction
  // The ACK that follows is sent after the DUT's host-timeout on purpose. The DUT pulses its PID-decoded
  // output for it anyway, so the endpoint model must not retire the IN packet because of it: the packet
  // has to stay available, otherwise a DUT that correctly ignores the ACK would answer NAK just because the
  // endpoint had no data left.
  virtual function void host_late_ack();
  endfunction
  // Endpoint buffer full / free: 0 drives endpoint_space_available low, 1 high, -1 back to the buffer model.
  virtual function void host_force_space(int v);
  endfunction
endclass

class usb_packet_sequence extends uvm_sequence #(phy_tx);
    `uvm_object_utils(usb_packet_sequence)
    `uvm_declare_p_sequencer(phy_sqr)


//class usb_packet_sequence extends uvm_sequence #(phy_tx);

//  `uvm_object_utils(usb_packet_sequence)

  // Complete USB 2.0 PID values
  localparam bit [7:0] PID_OUT    = 8'hE1;
  localparam bit [7:0] PID_IN     = 8'h69;
  localparam bit [7:0] PID_SOF    = 8'hA5;
  localparam bit [7:0] PID_SETUP  = 8'h2D;
  localparam bit [7:0] PID_PING   = 8'hB4;

  localparam bit [7:0] PID_DATA0  = 8'hC3;
  localparam bit [7:0] PID_DATA1  = 8'h4B;
  localparam bit [7:0] PID_DATA2  = 8'h87;
  localparam bit [7:0] PID_MDATA  = 8'h0F;

  localparam bit [7:0] PID_ACK    = 8'hD2;
  localparam bit [7:0] PID_NAK    = 8'h5A;
  localparam bit [7:0] PID_STALL  = 8'h1E;
  localparam bit [7:0] PID_NYET   = 8'h96;

  // ------------------------------------------------------------------------------------------
  // Bus timing (USB 2.0 7.1.18, 8.7.2).  Everything below is computed from the bit times and the
  // clock frequency by timing_init(), so it follows the speed mode and the clock automatically.
  //
  //   host -> host gap  (token -> DATA, SOF -> token ...)   LS/FS 2 .. 7.5 bit times, HS 88 .. 192
  //   host answering a device packet (ACK, next token)       LS/FS 2 .. 7.5 bit times, HS  8 .. 192
  //   one byte on the wire = 8 bit times                      LS 320 clk, FS 40 clk, HS 1 clk @60 MHz
  //   host timeout, device must have timed out by            LS/FS 18 bit times, HS 816 bit times
  //
  // Switches (plusargs, see the verification guide, section 7):
  //   +HOST_GAP_MODE=typ|min|max|raw   which legal gap to use (raw = inter_packet_idle as written)
  //   +HOST_GAP=<clk>                  fixed idle clocks after every host packet (implies raw)
  //   +HOST_RSP_GAP=<clk>              fixed idle clocks before a host packet that follows a DUT packet
  //   +PHY_BYTE_PACING=0               one byte per clock at every speed (old behaviour)
  // ------------------------------------------------------------------------------------------
  typedef enum {GAP_TYP, GAP_MIN, GAP_MAX, GAP_RAW} gap_mode_e;
  gap_mode_e   gap_mode          = GAP_TYP;   // a sequence may set GAP_RAW to send a deliberately illegal gap

  // Idle clocks inserted after each host packet (after the rx_active tail).  Computed unless gap_mode = GAP_RAW.
  int unsigned inter_packet_idle = 2;
  // Idle clocks before a host packet that follows a DUT packet (host ACK, next token after NAK ...).
  int unsigned host_resp_idle    = 0;
  // Clocks per byte on the RX interface (rx_byte_valid spacing inside a packet).
  int unsigned rx_byte_period    = 1;
  // Derived limits in clocks, available to the sequences.
  real         clk_mhz           = 60.0;
  int unsigned clks_per_bit_x8   = 1;      // clocks for one byte (8 bit times), at least 1
  int unsigned host_timeout_clks = 0;      // upper host timeout (18 bit times LS/FS, 816 HS): DUT must have given up
  int unsigned to_ok_clks        = 0;      // lower host timeout (16 bit times LS/FS, 736 HS): a packet sent this soon must be accepted
  int unsigned edge_margin       = 6;      // clocks kept away from the timeout limits by the edge tests (+EDGE_MARGIN=n)
  int unsigned frame_clks        = 0;      // one frame (LS/FS 1 ms) or microframe (HS 125 us)
  int unsigned ipd_min_clks, ipd_max_clks; // host -> host
  int unsigned hr_min_clks,  hr_max_clks;  // host answering a device packet
  protected bit after_dut;                 // last thing on the bus was a DUT packet

  // Number of extra clocks rx_active stays high after the rx_eop cycle (new RTL: 1).
  int unsigned rx_active_tail_cycles = 1;

  // Optional link to the endpoint model (set by the test).
  usb_tgt_listener tgt;

  function new(string name = "usb_packet_sequence");
    super.new(name);
  endfunction

  // ---------------------------------------------------------------- bus timing
  function int unsigned ceil_clk(real bit_times, real clk_per_bit);
    return int'($ceil(bit_times * clk_per_bit - 0.05));
  endfunction
  function int unsigned floor_clk(real bit_times, real clk_per_bit);
    return int'($floor(bit_times * clk_per_bit + 0.05));
  endfunction

  virtual function void timing_init();
    real         bit_ns, cpb;                       // bit period [ns], clocks per bit time
    real         ipd_lo, ipd_hi, ipd_ty, hr_lo, hr_hi, hr_ty, to_hi;
    int unsigned tgt, lat;
    string       s;
    int unsigned v;
    int unsigned pacing;
    gap_mode_e   mode;

    clk_mhz = p_sequencer.vif.clk_mhz;
    if (clk_mhz <= 0.0) clk_mhz = 60.0;
    case (p_sequencer.vif.speed)
      2'b00:   begin bit_ns = 1000.0/1.5;   ipd_lo = 2;  ipd_hi = 7.5; ipd_ty = 4;   hr_lo = 2; hr_hi = 7.5; hr_ty = 4;  to_hi = 18;  end
      2'b01:   begin bit_ns = 1000.0/12.0;  ipd_lo = 2;  ipd_hi = 7.5; ipd_ty = 4;   hr_lo = 2; hr_hi = 7.5; hr_ty = 4;  to_hi = 18;  end
      default: begin bit_ns = 1000.0/480.0; ipd_lo = 88; ipd_hi = 192; ipd_ty = 100; hr_lo = 8; hr_hi = 192; hr_ty = 32; to_hi = 816; end
    endcase
    cpb = bit_ns * clk_mhz / 1000.0;

    ipd_min_clks = ceil_clk(ipd_lo, cpb);  ipd_max_clks = floor_clk(ipd_hi, cpb);
    hr_min_clks  = ceil_clk(hr_lo,  cpb);  hr_max_clks  = floor_clk(hr_hi,  cpb);
    host_timeout_clks = ceil_clk(to_hi, cpb);
    to_ok_clks        = floor_clk((p_sequencer.vif.speed == 2'b10) ? 736.0 : 16.0, cpb);
    void'($value$plusargs("EDGE_MARGIN=%d", edge_margin));
    clks_per_bit_x8   = int'($floor(8.0 * cpb + 0.5)); if (clks_per_bit_x8 < 1) clks_per_bit_x8 = 1;
    frame_clks        = int'($floor((p_sequencer.vif.speed == 2'b10 ? 125.0 : 1000.0) * clk_mhz + 0.5));

    // byte pacing on the RX interface
    pacing = 1;
    void'($value$plusargs("PHY_BYTE_PACING=%d", pacing));
    rx_byte_period = pacing ? clks_per_bit_x8 : 1;

    // host -> host gap: clocks from the rx_eop cycle to the next rx_sop cycle = 1 (tail) + idle + 1
    mode = gap_mode;
    if ($value$plusargs("HOST_GAP_MODE=%s", s)) begin
      case (s)
        "typ": mode = GAP_TYP;
        "min": mode = GAP_MIN;
        "max": mode = GAP_MAX;
        "raw": mode = GAP_RAW;
        default: `uvm_warning("TIMING", $sformatf("unknown +HOST_GAP_MODE=%s (typ|min|max|raw)", s))
      endcase
    end
    if ($value$plusargs("HOST_GAP=%d", v)) begin inter_packet_idle = v; mode = GAP_RAW; end
    gap_mode = mode;
    if (mode != GAP_RAW) begin
      case (mode)
        GAP_MIN: tgt = ipd_min_clks;
        GAP_MAX: tgt = ipd_max_clks - 1;
        default: tgt = ceil_clk(ipd_ty, cpb);
      endcase
      if (tgt < ipd_min_clks) tgt = ipd_min_clks;
      inter_packet_idle = (tgt > rx_active_tail_cycles + 1) ? tgt - rx_active_tail_cycles - 1 : 0;
    end

    // host answering a DUT packet: the sequence sees the DUT packet about 3 clocks after its end
    lat = 3;
    case (mode)
      GAP_MIN: tgt = hr_min_clks + 2;
      GAP_MAX: tgt = hr_max_clks - 4;
      default: tgt = ceil_clk(hr_ty, cpb);
    endcase
    if (tgt < hr_min_clks + 2) tgt = hr_min_clks + 2;
    host_resp_idle = (tgt > lat) ? tgt - lat : 0;
    if ($value$plusargs("HOST_RSP_GAP=%d", v)) host_resp_idle = v;
  endfunction

  virtual task pre_start();
    super.pre_start();
    if (p_sequencer.vif.clk_mhz <= 0.0) wait (p_sequencer.vif.clk_mhz > 0.0);
    timing_init();
  endtask

  // Idle until 'total' clocks have passed since 'start_ns' (simulation time in ns), e.g. the rest of a (micro)frame.
  protected task idle_until(input real start_ns, input int unsigned total);
    real clk_ns; int unsigned done, n;
    clk_ns = 1000.0 / clk_mhz;
    done   = int'(($realtime / 1ns - start_ns) / clk_ns);
    n      = (total > done) ? total - done : 0;
    send_idle(n);
  endtask

  // Idle that is owed before a host packet when the previous packet came from the DUT.
  protected task host_resp_wait();
    if (after_dut) begin
      after_dut = 0;
      send_idle(host_resp_idle);
    end
  endtask

  // rx_active tail (protocol_layer_top spec): rx_active stays high for
  // rx_active_tail_cycles clock(s) AFTER the cycle that carries rx_eop.
  // During the tail rx_byte_valid / rx_sop / rx_eop are 0.
  protected task send_rx_tail();
    phy_tx req;
    repeat (rx_active_tail_cycles) begin
      req = phy_tx::type_id::create("tail_req");
      start_item(req);
      req.rx_active      = 1'b1;
      req.rx_sop         = 1'b0;
      req.rx_eop         = 1'b0;
      req.rx_byte        = 8'h00;
      req.rx_byte_valid  = 1'b0;
      req.rx_stuff_error = 1'b0;
      req.rx_sync_error  = 1'b0;
      req.rx_align_error = 1'b0;
      req.rx_line_error  = 1'b0;
      finish_item(req);
    end
  endtask

  // Drive one byte on the PHY-side RX interface.
  protected task send_byte(
    input bit [7:0] data,
    input bit       sop,
    input bit       eop
  );
    phy_tx req;

    req = phy_tx::type_id::create("req");
    start_item(req);

    req.rx_active      = 1'b1;
    req.rx_sop         = sop;
    req.rx_eop         = eop;
    req.rx_byte        = data;
    req.rx_byte_valid  = 1'b1;

    req.rx_stuff_error = 1'b0;
    req.rx_sync_error  = 1'b0;
    req.rx_align_error = 1'b0;
    req.rx_line_error  = 1'b0;

    finish_item(req);
    if (eop) send_rx_tail();
    else     send_byte_wait();
  endtask

  // One byte takes 8 bit times on the wire: rx_active stays high, rx_byte_valid is low for the rest
  // of the byte period (LS 320 clocks, FS 40 clocks, HS 1 clock at 60 MHz).
  protected task send_byte_wait();
    phy_tx req;
    repeat (rx_byte_period - 1) begin
      req = phy_tx::type_id::create("wait_req");
      start_item(req);
      req.rx_active      = 1'b1;
      req.rx_sop         = 1'b0;
      req.rx_eop         = 1'b0;
      req.rx_byte        = 8'h00;
      req.rx_byte_valid  = 1'b0;
      req.rx_stuff_error = 1'b0;
      req.rx_sync_error  = 1'b0;
      req.rx_align_error = 1'b0;
      req.rx_line_error  = 1'b0;
      finish_item(req);
    end
  endtask

  // Drive idle between packets.
  protected task send_idle(input int unsigned cycles = 2);
    phy_tx req;

    repeat (cycles) begin
      req = phy_tx::type_id::create("idle_req");
      start_item(req);

      req.rx_active      = 1'b0;
      req.rx_sop         = 1'b0;
      req.rx_eop         = 1'b0;
      req.rx_byte        = 8'h00;
      req.rx_byte_valid  = 1'b0;

      req.rx_stuff_error = 1'b0;
      req.rx_sync_error  = 1'b0;
      req.rx_align_error = 1'b0;
      req.rx_line_error  = 1'b0;

      finish_item(req);
    end
  endtask

  // USB token/SOF CRC5.
  // Input bits are processed LSB first.
  protected function automatic bit [4:0] calc_crc5(
    input bit [10:0] data
  );
    bit [4:0] crc;
    bit       feedback;

    crc = 5'h1F;

    for (int i = 0; i < 11; i++) begin
      feedback = crc[0] ^ data[i];
      crc      = crc >> 1;

      if (feedback)
        crc = crc ^ 5'h14;
    end

    return ~crc;
  endfunction

  // USB DATA CRC16.
  // Payload bytes and bits are processed LSB first.
  
  protected function automatic bit [15:0] calc_crc16(
    input byte unsigned payload[]
  );
    bit [15:0] crc;
    bit        feedback;

    crc = 16'hFFFF;

    foreach (payload[i]) begin
      for (int j = 0; j < 8; j++) begin
        feedback = crc[0] ^ payload[i][j];
        crc      = crc >> 1;

        if (feedback)
          crc = crc ^ 16'hA001;
      end
    end

    return ~crc;
  endfunction

  // OUT / IN / SETUP / PING token packet:
  // PID + ADDR/ENDP field + CRC5.
  protected task send_token_packet(
    input bit [7:0] pid,
    input bit [6:0] dev_addr,
    input bit [3:0] ep_num
  );
    bit [10:0] token_data;
    bit [4:0]  crc5;
    bit [7:0]  token_byte0;
    bit [7:0]  token_byte1;

    host_resp_wait();

    token_data = {ep_num, dev_addr};
    crc5       = calc_crc5(token_data);

    // Tell the endpoint model which endpoint / PID this token addresses
    // BEFORE the first byte reaches the DUT.
    if (tgt != null) tgt.host_token(dev_addr, ep_num, pid[3:0]);

    // ADDR[6:0] and ENDP[0]
    token_byte0 = {ep_num[0], dev_addr};

    // CRC5[4:0] and ENDP[3:1]
    token_byte1 = {crc5, ep_num[3:1]};

    send_byte(pid,          1'b1, 1'b0);
    send_byte(token_byte0,  1'b0, 1'b0);
    send_byte(token_byte1,  1'b0, 1'b1);
   // send_byte('h00,  1'b0, 1'b1);

    send_idle(inter_packet_idle);
  endtask

  // DATA0 / DATA1 / DATA2 / MDATA packet:
  // PID + payload + CRC16.
  protected task send_data_packet(
    input bit [7:0] pid,
    input byte unsigned payload[]
  );
    bit [15:0] crc16;

    host_resp_wait();
    crc16 = calc_crc16(payload);

    send_byte(pid, 1'b1, 1'b0);

    foreach (payload[i])
      send_byte(payload[i], 1'b0, 1'b0);

    // USB CRC16 is transmitted least-significant byte first.
    send_byte(crc16[7:0],  1'b0, 1'b0);
    send_byte(crc16[15:8], 1'b0, 1'b1);

    send_idle(inter_packet_idle);
  endtask

  // Zero-length DATA packet.
  protected task send_zlp(input bit [7:0] pid);
    byte unsigned empty_payload[];

    empty_payload = new[0];
    send_data_packet(pid, empty_payload);
  endtask

  // ACK / NAK / STALL / NYET handshake packet.
  // A handshake packet contains only its PID.
  protected task send_handshake_packet(input bit [7:0] pid);
    host_resp_wait();
    send_byte(pid, 1'b1, 1'b1);
    send_idle(inter_packet_idle);
  endtask

  // SOF packet: PID + 11-bit frame number + CRC5.
  protected task send_sof_packet(input bit [10:0] frame_number);
    bit [4:0] crc5;
    bit [7:0] sof_byte0;
    bit [7:0] sof_byte1;

    host_resp_wait();
    crc5      = calc_crc5(frame_number);
    sof_byte0 = frame_number[7:0];
    sof_byte1 = {crc5, frame_number[10:8]};

    send_byte(PID_SOF,  1'b1, 1'b0);
    send_byte(sof_byte0, 1'b0, 1'b0);
    send_byte(sof_byte1, 1'b0, 1'b1);

    send_idle(inter_packet_idle);
  endtask

//newly added
 int unsigned response_timeout_cycles = 1000;

  protected task wait_device_response(output phy_rsp rsp,
                                      output bit got_response);
    bit timeout_expired;
    rsp = null;
    got_response = 0;
    timeout_expired = 0;

    // Poll the fifo instead of forking a blocking get() and killing it on timeout:
    // a killed get() stays registered in the fifo and swallows the next response.
    for (int unsigned i = 0; i < response_timeout_cycles && !got_response; i++) begin
      if (p_sequencer.response_fifo.try_get(rsp)) got_response = 1;
      else @(posedge p_sequencer.vif.clk);
    end
    timeout_expired = !got_response;
    if (got_response) after_dut = 1;

    if (!got_response || timeout_expired)
      `uvm_error("USB_RSP",
        $sformatf("Timed out waiting for DUT response (%0d cycles)",
                  response_timeout_cycles))
    else
      `uvm_info("USB_RSP",rsp.convert2string(),UVM_MEDIUM)
  endtask

  protected function bit is_handshake_pid(bit [7:0] pid);
    return (pid inside {PID_ACK,PID_NAK,PID_STALL,PID_NYET});
  endfunction

  protected function bit is_data_pid(bit [7:0] pid);
    return (pid inside {PID_DATA0,PID_DATA1,PID_DATA2,PID_MDATA});
  endfunction

  protected function bit check_response_crc16(phy_rsp rsp);
    byte unsigned payload[];
    bit [15:0] expected_crc, received_crc;
    int n;

    if (rsp==null || rsp.bytes.size()<3) return 0;
    n=rsp.bytes.size()-3; // Exclude PID and final two CRC bytes
    payload=new[n];
    for (int i=0;i<n;i++) payload[i]=rsp.bytes[i+1];

    expected_crc=calc_crc16(payload);
    received_crc={rsp.bytes[rsp.bytes.size()-1],
                  rsp.bytes[rsp.bytes.size()-2]};
    return (expected_crc==received_crc);
  endfunction

  //----------------------------------------------------------------
  // Extra stimulus helpers added for the negative / timing tests.
  // The original helpers above are unchanged.
  //----------------------------------------------------------------

  // Same as send_byte() but with the four PHY error flags exposed.
  protected task send_byte_ex(
    input bit [7:0] data,
    input bit       sop,
    input bit       eop,
    input bit       stuff_err = 1'b0,
    input bit       sync_err  = 1'b0,
    input bit       align_err = 1'b0,
    input bit       line_err  = 1'b0
  );
    phy_tx req;

    req = phy_tx::type_id::create("req");
    start_item(req);

    req.rx_active      = 1'b1;
    req.rx_sop         = sop;
    req.rx_eop         = eop;
    req.rx_byte        = data;
    req.rx_byte_valid  = 1'b1;

    req.rx_stuff_error = stuff_err;
    req.rx_sync_error  = sync_err;
    req.rx_align_error = align_err;
    req.rx_line_error  = line_err;

    finish_item(req);
    if (eop) send_rx_tail();
    else     send_byte_wait();
  endtask

  // Send a prepared packet byte by byte.
  //   abort_after : 0 = send everything with rx_eop on the last byte.
  //                 N = send only the first N bytes, then drop rx_active
  //                     without rx_eop (aborted packet).
  //   err_at      : byte index (0 = PID) that carries the PHY error flags,
  //                 -1 = none.
  //   err_flags   : {stuff, sync, align, line}
  protected task send_packet_bytes(
    input byte unsigned pkt[],
    input int unsigned  abort_after = 0,
    input int           err_at      = -1,
    input bit [3:0]     err_flags   = 4'b0000
  );
    int unsigned n;
    bit aborting;

    host_resp_wait();
    n        = pkt.size();
    aborting = (abort_after != 0) && (abort_after < n);
    if (aborting) n = abort_after;

    for (int unsigned i = 0; i < n; i++) begin
      bit last;
      bit hit;
      last = (i == pkt.size() - 1) && !aborting;
      hit  = (err_at >= 0) && (i == err_at);
      send_byte_ex(pkt[i], (i == 0), last,
                   hit & err_flags[3], hit & err_flags[2],
                   hit & err_flags[1], hit & err_flags[0]);
    end
    send_idle(inter_packet_idle);
  endtask

  // Token with optional corruption.
  //   crc5_xor : XOR mask applied to the 5-bit CRC5 field.
  //   pid_xor  : XOR mask applied to the full PID byte (breaks the check field).
  protected task send_token_packet_ex(
    input bit [7:0] pid,
    input bit [6:0] dev_addr,
    input bit [3:0] ep_num,
    input bit [4:0] crc5_xor      = 5'h00,
    input bit [7:0] pid_xor       = 8'h00,
    input int unsigned abort_after = 0
  );
    byte unsigned pkt[];
    bit [4:0] crc5;

    crc5 = calc_crc5({ep_num, dev_addr});
    if (tgt != null) begin
      tgt.host_token(dev_addr, ep_num, pid[3:0]);
      // A bad token is ignored by the DUT, so a DATA packet that follows it belongs to no transaction:
      // the endpoint model must drop it instead of counting it as a (zero-length) OUT packet.
      if (crc5_xor != 0 || pid_xor != 0 || abort_after != 0) tgt.host_corrupt_data();
    end

    pkt    = new[3];
    pkt[0] = pid ^ pid_xor;
    pkt[1] = {ep_num[0], dev_addr};
    pkt[2] = {(crc5 ^ crc5_xor), ep_num[3:1]};
    send_packet_bytes(pkt, abort_after);
  endtask

  // DATA packet with optional corruption.
  //   crc_xor     : XOR mask applied to the 16-bit CRC as sent on the wire
  //                 (bit 0..7 = first wire byte, bit 8..15 = second).
  //   pid_xor     : XOR mask applied to the PID byte.
  //   abort_after : see send_packet_bytes().
  //   err_at / err_flags : see send_packet_bytes().
  protected task send_data_packet_ex(
    input bit [7:0]     pid,
    input byte unsigned payload[],
    input bit [15:0]    crc_xor     = 16'h0000,
    input bit [7:0]     pid_xor     = 8'h00,
    input int unsigned  abort_after = 0,
    input int           err_at      = -1,
    input bit [3:0]     err_flags   = 4'b0000
  );
    byte unsigned pkt[];
    bit [15:0] crc16;
    int unsigned n;

    if (tgt != null && (crc_xor != 0 || pid_xor != 0 || abort_after != 0 || (err_at >= 0 && err_flags != 0)))
      tgt.host_corrupt_data();

    crc16 = calc_crc16(payload);
    n     = payload.size();
    pkt   = new[n + 3];

    pkt[0] = pid ^ pid_xor;
    foreach (payload[i]) pkt[i + 1] = payload[i];
    pkt[n + 1] = crc16[7:0]  ^ crc_xor[7:0];
    pkt[n + 2] = crc16[15:8] ^ crc_xor[15:8];

    send_packet_bytes(pkt, abort_after, err_at, err_flags);
  endtask

  // Wait for a DUT response but treat "no response" as a valid outcome.
  // response_timeout_cycles is the wait window.
  protected task wait_optional_response(output phy_rsp rsp, output bit got);
    got = 0;
    rsp = null;
    // polled, see wait_device_response
    for (int unsigned i = 0; i < response_timeout_cycles && !got; i++) begin
      if (p_sequencer.response_fifo.try_get(rsp)) got = 1;
      else @(posedge p_sequencer.vif.clk);
    end
    if (got) after_dut = 1;
  endtask

  // Throw away any response packets that are still waiting in the fifo.
  protected task flush_responses();
    phy_rsp junk;
    while (p_sequencer.response_fifo.try_get(junk)) ;
  endtask




endclass


//------------------------------------------------------------
//FILE: usb_out_sequence.sv
//------------------------------------------------------------

class usb_out_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_out_sequence)

  rand bit [6:0] dev_addr;
  rand bit [3:0] ep_num;
  rand bit [7:0] data_pid;
  rand byte unsigned payload[];

  function new(string name = "usb_out_sequence");
    super.new(name);
  endfunction

  // This basic sequence supports DATA0/DATA1 OUT packets.
  // The endpoint model/transaction layer must select the correct toggle.
  constraint c_data_pid {
    data_pid inside {PID_DATA0, PID_DATA1};
  }

  // Permit ZLPs. Apply the endpoint's configured MPS limit in the test.
  constraint c_payload_size {
    payload.size() inside {[0:1024]};
  }

  virtual task body();
    phy_rsp rsp;
    bit got_response;

    send_token_packet(PID_OUT,dev_addr,ep_num);
    send_data_packet(data_pid,payload);

    wait_device_response(rsp,got_response);
    if (!got_response) return;

    if (rsp.bytes.size()!=1) begin
      `uvm_error("USB_OUT","Expected one-byte handshake from DUT")
      return;
    end

    case (rsp.get_pid())
      PID_ACK:  `uvm_info("USB_OUT","DUT returned ACK",UVM_LOW)
      PID_NAK:  `uvm_info("USB_OUT","DUT returned NAK",UVM_LOW)
      PID_STALL:`uvm_info("USB_OUT","DUT returned STALL",UVM_LOW)
      PID_NYET: `uvm_info("USB_OUT","DUT returned NYET",UVM_LOW)
      default:  `uvm_error("USB_OUT",
                  $sformatf("Unexpected response PID %02h",rsp.get_pid()))
    endcase
  endtask

//IMPORTANT: This body is for non-isochronous OUT endpoints. For isochronous OUT, do not wait for an ACK/NAK/STALL handshake.

endclass


//------------------------------------------------------------
//FILE: usb_in_sequence.sv
//------------------------------------------------------------

class usb_in_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_in_sequence)

  rand bit [6:0] dev_addr;
  rand bit [3:0] ep_num;

  function new(string name = "usb_in_sequence");
    super.new(name);
  endfunction

    virtual task body();
        phy_rsp rsp;
        bit got_response;
        bit [7:0] response_pid;

        send_token_packet(PID_IN,dev_addr,ep_num);
        wait_device_response(rsp,got_response);
        if (!got_response) return;

        response_pid=rsp.get_pid();

        if (is_data_pid(response_pid)) begin
          if (!check_response_crc16(rsp)) begin
            `uvm_error("USB_IN","Bad DUT DATA CRC16; host ACK not sent")
            return;
          end

          `uvm_info("USB_IN",
            $sformatf("Valid DUT DATA packet PID=%02h, total bytes=%0d",
                      response_pid,rsp.bytes.size()),UVM_LOW)

          // Host ACK follows only a complete, CRC-valid DATA packet.
          send_handshake_packet(PID_ACK);
        end
        else if (is_handshake_pid(response_pid)) begin
          if (rsp.bytes.size()!=1)
            `uvm_error("USB_IN","Malformed handshake response")
          else
            `uvm_info("USB_IN",
              $sformatf("DUT returned handshake %02h",response_pid),UVM_LOW)
        end
        else begin
          `uvm_error("USB_IN",
            $sformatf("Unexpected IN response PID %02h",response_pid))
        end
      endtask
  
endclass


//------------------------------------------------------------
//FILE: usb_setup_sequence.sv
//------------------------------------------------------------

class usb_setup_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_setup_sequence)

  // Default values target the default-address control endpoint.
  // These are configurable before start().
  bit [6:0] dev_addr = 7'd0;
  bit [3:0] ep_num   = 4'd0;

  // USB SETUP request is exactly 8 bytes.
  byte unsigned setup_payload[8];

  function new(string name = "usb_setup_sequence");
    super.new(name);

    // Default request: GET_DESCRIPTOR(Device).
    setup_payload[0] = 8'h80; // bmRequestType
    setup_payload[1] = 8'h06; // GET_DESCRIPTOR
    setup_payload[2] = 8'h00; // Descriptor index
    setup_payload[3] = 8'h01; // Device descriptor type
    setup_payload[4] = 8'h00; // wIndex low
    setup_payload[5] = 8'h00; // wIndex high
    setup_payload[6] = 8'h12; // wLength low: 18 bytes
    setup_payload[7] = 8'h00; // wLength high
  endfunction

  // Optional helper to restore the default GET_DESCRIPTOR request.
  function void set_get_device_descriptor();
    dev_addr = 7'd0;
    ep_num   = 4'd0;

    setup_payload[0] = 8'h80;
    setup_payload[1] = 8'h06;
    setup_payload[2] = 8'h00;
    setup_payload[3] = 8'h01;
    setup_payload[4] = 8'h00;
    setup_payload[5] = 8'h00;
    setup_payload[6] = 8'h12;
    setup_payload[7] = 8'h00;
  endfunction

  virtual task body();
    byte unsigned payload[];
    phy_rsp rsp;
    bit got_response;

    if (ep_num!=0) begin
      `uvm_error("SETUP_SEQ","SETUP must target endpoint zero")
      return;
    end

    payload=new[8];
    foreach(setup_payload[i]) payload[i]=setup_payload[i];

    send_token_packet(PID_SETUP,dev_addr,ep_num);
    send_data_packet(PID_DATA0,payload);

    wait_device_response(rsp,got_response);
    if (!got_response) return;

    if (rsp.bytes.size()!=1 || rsp.get_pid()!=PID_ACK)
      `uvm_error("SETUP_SEQ",
        $sformatf("Expected ACK after SETUP; received PID %02h",
                  rsp.get_pid()))
    else
      `uvm_info("SETUP_SEQ","DUT ACKed SETUP",UVM_LOW)
  endtask
  
endclass


//------------------------------------------------------------
//FILE: usb_ping_sequence.sv
//------------------------------------------------------------

class usb_ping_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_ping_sequence)

  rand bit [6:0] dev_addr;
  rand bit [3:0] ep_num;

  function new(string name = "usb_ping_sequence");
    super.new(name);
  endfunction

  virtual task body();
    phy_rsp rsp;
    bit got_response;

    send_token_packet(PID_PING,dev_addr,ep_num);
    wait_device_response(rsp,got_response);
    if (!got_response) return;

    if (rsp.bytes.size()!=1 || !is_handshake_pid(rsp.get_pid()))
      `uvm_error("USB_PING",
        $sformatf("Unexpected PING response PID %02h",rsp.get_pid()))
    else
      `uvm_info("USB_PING",
        $sformatf("DUT PING response PID %02h",rsp.get_pid()),UVM_LOW)
  endtask
  
endclass


//------------------------------------------------------------
//FILE: usb_host_ack_sequence.sv
//------------------------------------------------------------

class usb_host_ack_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_host_ack_sequence)

  function new(string name = "usb_host_ack_sequence");
    super.new(name);
  endfunction

  virtual task body();
    `uvm_info(get_type_name(),
              "Host ACK handshake sequence started",
              UVM_MEDIUM)

    // Start this sequence only after the host monitor confirms that the
    // device returned a valid DATA packet during an IN transaction.
    send_handshake_packet(PID_ACK);

    `uvm_info(get_type_name(),
              "Host ACK handshake sent",
              UVM_MEDIUM)
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_sof_sequence.sv
//------------------------------------------------------------

class usb_sof_sequence extends usb_packet_sequence;

  `uvm_object_utils(usb_sof_sequence)

  rand bit [10:0] frame_number;

  function new(string name = "usb_sof_sequence");
    super.new(name);
  endfunction

  virtual task body();
    `uvm_info(get_type_name(),
              $sformatf("Sending SOF, frame/microframe number=%0d",
                        frame_number),
              UVM_MEDIUM)

    // Sends exactly one SOF packet. A scheduler must generate periodic SOFs.
    send_sof_packet(frame_number);

    `uvm_info(get_type_name(),
              "Single SOF packet sent",
              UVM_MEDIUM)
  endtask

endclass


//------------------------------------------------------------
//FILE: usb_transaction_sequence.sv
//------------------------------------------------------------

class usb_transaction_sequence extends uvm_sequence #(phy_tx);

  `uvm_object_utils(usb_transaction_sequence)

  typedef enum bit [2:0] {
    USB_OP_SETUP,
    USB_OP_OUT,
    USB_OP_IN,
    USB_OP_PING,
    USB_OP_SOF,
    USB_OP_HOST_ACK
  } usb_operation_e;

  // Select one operation per invocation. Do not randomize this blindly
  // unless the test intends to select a random operation.
  rand usb_operation_e operation;

  rand bit [6:0] dev_addr;
  rand bit [3:0] ep_num;
  rand byte unsigned out_payload[];
  rand bit [7:0] out_data_pid;
  rand bit [10:0] frame_number;

  function new(string name = "usb_transaction_sequence");
      super.new(name);

      dev_addr     = 7'd1;
      ep_num       = 4'd1;
      out_data_pid = 8'hC3;  // Default DATA0
      frame_number = 11'd0;
  endfunction
  
  constraint c_out_payload_size {
    out_payload.size() inside {[0:1024]};
  }

  constraint c_out_data_pid {
    out_data_pid inside {8'hC3, 8'h4B}; // DATA0 or DATA1
  }

  virtual task body();
    usb_setup_sequence     setup_seq;
    usb_out_sequence       out_seq;
    usb_in_sequence        in_seq;
    usb_ping_sequence      ping_seq;
    usb_sof_sequence       sof_seq;
    usb_host_ack_sequence  ack_seq;

    `uvm_info(get_type_name(),
              $sformatf("Starting selected USB operation: %s",
                        operation.name()),
              UVM_MEDIUM)

    case (operation)

      USB_OP_SETUP: begin
        setup_seq = usb_setup_sequence::type_id::create("setup_seq");
        setup_seq.dev_addr = dev_addr;
        setup_seq.ep_num   = ep_num;
        setup_seq.start(m_sequencer);
      end


        USB_OP_OUT: begin

          out_seq = usb_out_sequence::type_id::create("out_seq");

          // Check that the parent sequence has a legal DATA PID
          if (!(out_data_pid inside {8'hC3, 8'h4B})) begin
            `uvm_error("USB_TRANS_SEQ",
                       $sformatf("Invalid OUT DATA PID: 0x%02h", out_data_pid))
          end
          else begin

            // Assign transaction fields directly
            out_seq.dev_addr = dev_addr;
            out_seq.ep_num   = ep_num;
            out_seq.data_pid = out_data_pid;

            // Allocate and copy payload
            out_seq.payload = new[out_payload.size()];

            foreach (out_payload[i])
              out_seq.payload[i] = out_payload[i];

            `uvm_info("USB_TRANS_SEQ",
                      $sformatf("OUT: addr=%0d ep=%0d PID=0x%02h bytes=%0d",
                                dev_addr, ep_num,
                                out_data_pid, out_payload.size()),
                      UVM_MEDIUM)

            out_seq.start(m_sequencer);

          end
        end
      
      USB_OP_IN: begin
        in_seq = usb_in_sequence::type_id::create("in_seq");

        if (!in_seq.randomize() with {
              dev_addr == local::dev_addr;
              ep_num   == local::ep_num;
            }) begin
          `uvm_error("USB_TRANS_SEQ", "IN child sequence randomization failed")
        end
        else begin
          in_seq.start(m_sequencer);
        end
      end

      USB_OP_PING: begin
        ping_seq = usb_ping_sequence::type_id::create("ping_seq");

        if (!ping_seq.randomize() with {
              dev_addr == local::dev_addr;
              ep_num   == local::ep_num;
            }) begin
          `uvm_error("USB_TRANS_SEQ", "PING child sequence randomization failed")
        end
        else begin
          ping_seq.start(m_sequencer);
        end
      end

      USB_OP_SOF: begin
        sof_seq = usb_sof_sequence::type_id::create("sof_seq");

        if (!sof_seq.randomize() with {
              frame_number == local::frame_number;
            }) begin
          `uvm_error("USB_TRANS_SEQ", "SOF child sequence randomization failed")
        end
        else begin
          sof_seq.start(m_sequencer);
        end
      end

      USB_OP_HOST_ACK: begin
        // The test/virtual sequence must invoke this only after a valid
        // device DATA packet has been observed by the host monitor.
        ack_seq = usb_host_ack_sequence::type_id::create("ack_seq");
        ack_seq.start(m_sequencer);
      end

      default: begin
        `uvm_error("USB_TRANS_SEQ", "Unsupported USB operation")
      end

    endcase

    `uvm_info(get_type_name(),
              "Selected USB operation sequence completed",
              UVM_MEDIUM)
  endtask

endclass

/*
------------------------------------------------------------
EXAMPLE USAGE
------------------------------------------------------------

1. OUT transaction

usb_transaction_sequence trans_seq;

trans_seq = usb_transaction_sequence::type_id::create("trans_seq");

if (!trans_seq.randomize() with {
      operation == USB_OP_OUT;
      dev_addr == 7'd5;
      ep_num == 4'd1;
      out_data_pid == 8'hC3;
      out_payload.size() == 4;
      out_payload[0] == 8'h11;
      out_payload[1] == 8'h22;
      out_payload[2] == 8'h33;
      out_payload[3] == 8'h44;
    }) begin
  `uvm_error("TEST", "Transaction sequence randomization failed")
end
else begin
  trans_seq.start(env.host_agent.sequencer);
end

NOTE:
If your simulator does not resolve the enum literals in an inline
constraint from the test scope, qualify them with
usb_transaction_sequence::USB_OP_OUT, or set trans_seq.operation after
randomizing the other fields.

2. IN transaction

trans_seq = usb_transaction_sequence::type_id::create("in_seq");
trans_seq.operation = usb_transaction_sequence::USB_OP_IN;
trans_seq.dev_addr  = 7'd5;
trans_seq.ep_num    = 4'd1;
trans_seq.start(env.host_agent.sequencer);

3. SETUP transaction

usb_setup_sequence setup_seq;

setup_seq = usb_setup_sequence::type_id::create("setup_seq");
// Defaults to GET_DESCRIPTOR(Device), address 0, endpoint 0.
setup_seq.start(env.host_agent.sequencer);

4. Host ACK

// Call only after monitor confirms valid DATA from the device.
usb_host_ack_sequence ack_seq;

ack_seq = usb_host_ack_sequence::type_id::create("ack_seq");
ack_seq.start(env.host_agent.sequencer);


------------------------------------------------------------
PACKAGE INCLUDE ORDER
------------------------------------------------------------

The sequence item must be compiled before these sequence classes.
The base sequence must be included before all derived sequences.
The transaction sequence must be included last.

Example:

package usb_pl_seq_pkg;
  import uvm_pkg::*;
  `include "uvm_macros.svh"

  `include "phy_tx.sv"
  `include "usb_packet_sequence.sv"
  `include "usb_out_sequence.sv"
  `include "usb_in_sequence.sv"
  `include "usb_setup_sequence.sv"
  `include "usb_ping_sequence.sv"
  `include "usb_host_ack_sequence.sv"
  `include "usb_sof_sequence.sv"
  `include "usb_transaction_sequence.sv"
endpackage


------------------------------------------------------------
REMAINING INTEGRATION WORK
------------------------------------------------------------

These sequences are packet generators. They do not yet make the host BFM
a complete USB host model. The next required pieces are:

*/

