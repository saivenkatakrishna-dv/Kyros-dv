// ============================================================================
// usb_control_sequence_lib.sv
// USB 2.0 control-transfer host sequences for the protocol-layer testbench.
//
// Include after usb_packet_sequence_lib.sv and usb_seq_common.sv.
//
// What changed against the previous revision (the five sequences you already
// ran - ctrl_no_data, ctrl_in_basic, ctrl_out_basic, ctrl_in_multi_pkt,
// ctrl_out_multi_pkt - keep their stimulus):
//
//  * Base class now comes from usb_pl_seq_base (dev_addr, ep_num, ep0_mps,
//    response helpers, optional-response helper and CRC checks live there).
//  * ep0_mps follows the speed (LS 8, FS/HS 64) in pre_start(). The old fixed
//    64 broke every IN test at low speed.
//  * Sequences whose size depends on the MPS (exact_mps, multi_mps, zlp) now
//    size themselves in prepare(), when the speed is known.
//  * ctrl_in_zlp / exact_mps / multi_mps / toggle read the 128-byte
//    CONFIGURATION descriptor. The old sequences asked for 32..128 bytes of the
//    18-byte DEVICE descriptor, so they never produced the packets they
//    were named after.
//  * ctrl_out_toggle adds the wrong-PID (duplicate) sub-case.
//  * ctrl_back_to_back really starts with SET_ADDRESS (it sent
//    GET_DESCRIPTOR and then waited for a status ZLP).
//  * ctrl_data_crc_error uses a vendor OUT request and ends with a valid retry.
//  * ctrl_invalid_setup_length covers 7, 0, 1, 9 and 16 byte SETUP data.
//  * Negative sequences finish with a valid transfer to show recovery.
//  * NAK / STALL sequences need ep_model knobs (nak_in_tokens, nak_out_tokens,
//    stall_ep0_after_setup); the test sets them.
//  * New sequences for the planned tests are at the end of the file.
// ============================================================================

class usb_control_base_sequence extends usb_pl_seq_base;
  `uvm_object_utils(usb_control_base_sequence)

  byte unsigned setup_bytes[8];
  byte unsigned out_data[];

  int unsigned  out_pkt_size       = 0;    // OUT packet size, 0 = ep0_mps
  int           dup_after_packet   = -1;   // resend this OUT packet once (duplicate), -1 = off
  int unsigned  min_naks_expected  = 0;    // checked by check_naks()
  phy_rsp       last_in_rsp;               // last DATA packet of run_control_in_data_stage

  function new(string name = "usb_control_base_sequence");
    super.new(name);
    set_get_device_descriptor();
  endfunction

  // ------------------------------------------------------- SETUP contents
  function void set_get_descriptor(bit [7:0] dtype, int unsigned len);
    setup_bytes[0] = 8'h80; setup_bytes[1] = 8'h06;
    setup_bytes[2] = 8'h00; setup_bytes[3] = dtype;
    setup_bytes[4] = 8'h00; setup_bytes[5] = 8'h00;
    setup_bytes[6] = len[7:0]; setup_bytes[7] = len[15:8];
  endfunction

  function void set_get_device_descriptor();
    set_get_descriptor(8'h01, 18);               // wLength = 18
  endfunction

  function void set_set_address(bit [6:0] address);
    setup_bytes[0] = 8'h00; setup_bytes[1] = 8'h05;
    setup_bytes[2] = {1'b0, address}; setup_bytes[3] = 8'h00;
    setup_bytes[4] = 8'h00; setup_bytes[5] = 8'h00;
    setup_bytes[6] = 8'h00; setup_bytes[7] = 8'h00;
  endfunction

  function void set_vendor_control_out(int unsigned length);
    setup_bytes[0] = 8'h40; setup_bytes[1] = 8'h55;
    setup_bytes[2] = 8'h00; setup_bytes[3] = 8'h00;
    setup_bytes[4] = 8'h00; setup_bytes[5] = 8'h00;
    setup_bytes[6] = length[7:0]; setup_bytes[7] = length[15:8];
  endfunction

  // Vendor request, device to host. The data returned comes from the
  // payload the test preloads with tgt.host_in_data(0, ...).
  function void set_vendor_control_in(int unsigned length);
    setup_bytes[0] = 8'hC0; setup_bytes[1] = 8'h55;
    setup_bytes[2] = 8'h00; setup_bytes[3] = 8'h00;
    setup_bytes[4] = 8'h00; setup_bytes[5] = 8'h00;
    setup_bytes[6] = length[7:0]; setup_bytes[7] = length[15:8];
  endfunction

  function int unsigned setup_wlength();
    return {setup_bytes[7], setup_bytes[6]};
  endfunction

  function bit setup_is_in();
    return setup_bytes[0][7];
  endfunction

  protected function void get_setup_payload(output byte unsigned p[]);
    p = new[8];
    foreach (setup_bytes[i]) p[i] = setup_bytes[i];
  endfunction

  protected function void fill_out_data(int unsigned n, byte unsigned base = 8'h00);
    out_data = new[n];
    foreach (out_data[i]) out_data[i] = base + i;
  endfunction

  // --------------------------------------------------------- SETUP stage
  protected task send_setup_stage();
    byte unsigned p[];
    if (ep_num != 0) begin
      `uvm_error("CTRL_SETUP", "Control transfers must use endpoint zero")
      return;
    end
    get_setup_payload(p);
    send_token_packet(PID_SETUP, dev_addr, 4'd0);
    send_data_packet(PID_DATA0, p);
    expect_handshake(PID_ACK, "SETUP stage");
  endtask

  // -------------------------------------------------------- IN data stage
  // One control IN data packet. NAK retries the same IN token. A valid DATA
  // packet is ACKed unless send_host_ack is 0 (no-ACK retry test).
  protected task receive_control_in_packet(
      input  bit [7:0] expected_pid,
      input  bit       send_host_ack,
      output phy_rsp   data_rsp,
      output bit       got_data,
      output bit       got_nak);
    bit got; int unsigned retries;
    got_data = 0; got_nak = 0; data_rsp = null; retries = 0;
    forever begin
      send_token_packet(PID_IN, dev_addr, 4'd0);
      get_device_response(data_rsp, got);
      if (!got) return;
      if (data_rsp.bytes.size() == 1 && data_rsp.get_pid() == PID_NAK) begin
        got_nak = 1; nak_count++;
        if (retries >= max_nak_retries) begin
          `uvm_error("CTRL_IN", "IN remained NAK after retry limit")
          return;
        end
        retries++;
        continue;
      end
      if (data_rsp.bytes.size() == 1 && data_rsp.get_pid() == PID_STALL) begin
        `uvm_info("CTRL_IN", "Device returned STALL", UVM_LOW)
        return;
      end
      if (!is_data_pid(data_rsp.get_pid())) begin
        `uvm_error("CTRL_IN", $sformatf("Expected DATA packet, got PID %02h", data_rsp.get_pid()))
        return;
      end
      if (!check_response_crc16(data_rsp) || !spec_crc16_residual_ok(data_rsp)) begin
        `uvm_error("CTRL_IN", "DATA packet CRC16 invalid; host ACK suppressed")
        return;
      end
      if (data_rsp.get_pid() != expected_pid) begin
        `uvm_error("CTRL_IN", $sformatf("Toggle mismatch: expected %02h got %02h", expected_pid, data_rsp.get_pid()))
        return;
      end
      got_data = 1;
      if (send_host_ack) send_handshake_packet(PID_ACK);
      return;
    end
  endtask

  protected virtual task run_control_in_data_stage(input int unsigned requested_length,
                                                   input int unsigned stop_after_packets = 0,
                                                   input bit suppress_first_ack = 0);
    phy_rsp rsp; bit got_data, got_nak;
    int unsigned total, packets, plen;
    byte unsigned pl[];
    bit [7:0] pid;
    total = 0; packets = 0; pid = PID_DATA1;
    in_data.delete();
    while (total < requested_length) begin
      receive_control_in_packet(pid, !(suppress_first_ack && packets == 0), rsp, got_data, got_nak);
      if (!got_data) begin
        `uvm_error("CTRL_IN", "IN data stage did not return a valid DATA packet")
        return;
      end
      last_in_rsp = rsp;
      get_payload(rsp, pl);
      foreach (pl[i]) in_data.push_back(pl[i]);
      plen = pl.size();
      total += plen; packets++;
      if (stop_after_packets != 0 && packets >= stop_after_packets) return;
      // A short packet, including a ZLP, terminates the data stage.
      if (plen < ep0_mps) break;
      pid = (pid == PID_DATA1) ? PID_DATA0 : PID_DATA1;
    end
    `uvm_info("CTRL_IN", $sformatf("IN data stage complete: payload=%0d packets=%0d requested=%0d",
                                    total, packets, requested_length), UVM_LOW)
  endtask

  // ------------------------------------------------------- OUT data stage
  protected task send_control_out_packet(input bit [7:0] data_pid,
                                          input byte unsigned packet_data[]);
    phy_rsp rsp; bit got; int unsigned retries;
    retries = 0;
    forever begin
      send_token_packet(PID_OUT, dev_addr, 4'd0);
      send_data_packet(data_pid, packet_data);
      get_device_response(rsp, got);
      if (!got) return;
      if (rsp.bytes.size() == 1 && rsp.get_pid() == PID_ACK) begin
        exp_out.push_back(packet_data);
        return;
      end
      if (rsp.bytes.size() == 1 && rsp.get_pid() == PID_NAK && retries < max_nak_retries) begin
        nak_count++; retries++;
        continue;                                // retry identical DATA PID and payload
      end
      `uvm_error("CTRL_OUT", $sformatf("OUT packet expected ACK, got PID=%02h", rsp.get_pid()))
      return;
    end
  endtask

  // Resend a packet that was already accepted. The device must ACK it and
  // must not deliver the data a second time.
  protected task send_duplicate_out(input bit [7:0] data_pid, input byte unsigned packet_data[]);
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet(data_pid, packet_data);
    expect_handshake(PID_ACK, "duplicate OUT");
  endtask

  protected virtual task run_control_out_data_stage();
    int unsigned length, offset, chunk, csize, idx;
    byte unsigned packet_data[];
    bit [7:0] pid;
    length = out_data.size(); offset = 0; pid = PID_DATA1; idx = 0;
    csize = (out_pkt_size != 0) ? out_pkt_size : ep0_mps;
    if (length != setup_wlength())
      `uvm_warning("CTRL_OUT", $sformatf("out_data length %0d differs from SETUP wLength %0d", length, setup_wlength()))
    while (offset < length) begin
      chunk = (length - offset > csize) ? csize : (length - offset);
      packet_data = new[chunk];
      for (int i = 0; i < chunk; i++) packet_data[i] = out_data[offset + i];
      send_control_out_packet(pid, packet_data);
      if (dup_after_packet >= 0 && idx == dup_after_packet)
        send_duplicate_out(pid, packet_data);
      offset += chunk;
      pid = (pid == PID_DATA1) ? PID_DATA0 : PID_DATA1;
      idx++;
    end
  endtask

  // --------------------------------------------------------- status stage
  protected task send_status_out();
    byte unsigned empty[]; empty = new[0];
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet(PID_DATA1, empty);
    expect_handshake(PID_ACK, "Control IN status OUT");
  endtask

  protected task receive_status_in();
    phy_rsp rsp; bit got_data, got_nak;
    receive_control_in_packet(PID_DATA1, 1'b0, rsp, got_data, got_nak);
    if (!got_data) begin
      `uvm_error("CTRL_STATUS", "Expected DATA1 ZLP in IN status stage")
      return;
    end
    if (rsp.bytes.size() != 3) begin
      `uvm_error("CTRL_STATUS", $sformatf("Status DATA1 must be ZLP; received %0d total bytes", rsp.bytes.size()))
      return;
    end
    send_handshake_packet(PID_ACK);
    `uvm_info("CTRL_STATUS", "IN status DATA1 ZLP received and ACKed", UVM_LOW)
  endtask

  // ------------------------------------------------------ whole transfers
  protected task run_control_in_transfer();
    int unsigned requested;
    requested = setup_wlength();
    if (requested == 0) begin
      `uvm_error("CTRL_IN", "IN data transfer requested with wLength=0; this is a no-data request")
      return;
    end
    run_control_in_data_stage(requested);
    send_status_out();
  endtask

  protected task run_control_out_transfer();
    if (setup_wlength() == 0)
      `uvm_info("CTRL_OUT", "wLength=0: no DATA stage; proceeding to IN status", UVM_LOW)
    else run_control_out_data_stage();
    receive_status_in();
  endtask

  // Valid GET_DESCRIPTOR(Device) transfer, used as the "the DUT still works" step.
  protected task run_recovery_transfer();
    set_get_device_descriptor();
    send_setup_stage();
    run_control_in_transfer();
  endtask

  protected function void check_naks(string tag);
    if (nak_count < min_naks_expected)
      `uvm_error(tag, $sformatf("saw %0d NAK, expected at least %0d. Did the test set ep_m.nak_in_tokens / nak_out_tokens?",
                                nak_count, min_naks_expected))
    else
      `uvm_info(tag, $sformatf("%0d NAK handshakes seen before the transfer completed", nak_count), UVM_LOW)
  endfunction
endclass


// ============================================================================
// Priority 1: basic functional transfers
// ============================================================================
class ctrl_no_data_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_no_data_sequence)
  function new(string name = "ctrl_no_data_sequence");
    super.new(name);
    set_set_address(7'd5);
  endfunction
  virtual task body();
    send_setup_stage();
    receive_status_in();
  endtask
endclass

class ctrl_in_basic_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_basic_sequence)
  function new(string name = "ctrl_in_basic_sequence");
    super.new(name);
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_in_transfer();
  endtask
endclass

class ctrl_out_basic_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_basic_sequence)
  function new(string name = "ctrl_out_basic_sequence");
    super.new(name);
    fill_out_data(8, 8'h30);
    set_vendor_control_out(8);
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// GET_DESCRIPTOR(Configuration), 128 bytes: 2 packets at FS/HS, 16 at LS
class ctrl_in_multi_pkt_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_multi_pkt_sequence)

  function new(string name = "ctrl_in_multi_pkt_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 128);
  endfunction

  virtual task body();
    case (p_sequencer.vif.speed)
      2'b00: ep0_mps = 8;   // Low Speed
      2'b01: ep0_mps = 64;  // Full Speed
      2'b10: ep0_mps = 64;  // High Speed
      default: `uvm_fatal("CTRL_IN_MULTI", "Invalid USB speed")
    endcase
    send_setup_stage();
    run_control_in_transfer();
  endtask
endclass

// 24 bytes sent as three 8-byte packets (works at every speed)
class ctrl_out_multi_pkt_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_multi_pkt_sequence)
  function new(string name = "ctrl_out_multi_pkt_sequence");
    super.new(name);
    out_pkt_size = 8;
    fill_out_data(24, 8'h00);
    set_vendor_control_out(24);
  endfunction
endclass

// ============================================================================
// Priority 2: length, short packet and ZLP scenarios
// ============================================================================
// 18-byte device descriptor with wLength=32: always ends with a short packet
class ctrl_in_short_pkt_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_short_pkt_sequence)
  function new(string name = "ctrl_in_short_pkt_sequence");
    super.new(name);
    set_get_descriptor(8'h01, 32);
  endfunction
endclass

// Plan #7: the host asks for data (wLength > 0) and the endpoint has none. The first
// data-stage IN is answered with a DATA1 ZLP (send_zlp=1, no payload_in) and the data
// stage ends there. The empty data is preloaded into the endpoint model through
// tgt.host_in_data(0, ...), which the model returns for this vendor IN request.
class ctrl_in_zlp_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_zlp_sequence)
  function new(string name = "ctrl_in_zlp_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned none[];
    phy_rsp rsp;
    none = new[0];
    if (tgt == null) begin `uvm_error("CTRL_ZLP", "tgt bridge not set"); return; end
    tgt.host_in_data(4'd0, none);                 // endpoint returns zero bytes
    set_vendor_control_in(8);                     // wLength = 8 > 0
    send_setup_stage();
    run_control_in_data_stage(setup_wlength());
    rsp = last_in_rsp;
    if (rsp == null || rsp.bytes.size() != 3)
      `uvm_error("CTRL_ZLP", "data stage did not return a zero-length DATA packet")
    else if (rsp.get_pid() != PID_DATA1 || rsp.bytes[1] != 8'h00 || rsp.bytes[2] != 8'h00)
      `uvm_error("CTRL_ZLP", $sformatf("ZLP must be DATA1 with CRC16 0000, got PID %02h CRC %02h %02h",
                                       rsp.get_pid(), rsp.bytes[1], rsp.bytes[2]))
    if (in_data.size() != 0)
      `uvm_error("CTRL_ZLP", $sformatf("expected no payload, got %0d bytes", in_data.size()))
    send_status_out();
  endtask
endclass

// Extra case (not a plan row): the data ends exactly on a packet boundary but wLength is
// larger, so the device terminates the data stage with a ZLP after the full packets.
// 128 bytes of config descriptor, wLength 192. The model appends the ZLP (auto_ctrl_zlp=1).
class ctrl_in_zlp_after_full_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_zlp_after_full_sequence)
  function new(string name = "ctrl_in_zlp_after_full_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 192);
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_in_data_stage(setup_wlength());
    if (last_in_rsp == null || last_in_rsp.bytes.size() != 3)
      `uvm_error("CTRL_ZLP2", "data stage did not end with a zero-length DATA packet")
    if (in_data.size() != 128)
      `uvm_error("CTRL_ZLP2", $sformatf("expected 128 payload bytes before the ZLP, got %0d", in_data.size()))
    send_status_out();
  endtask
endclass

// wLength = EP0 MPS: one full-size packet, no ZLP
class ctrl_in_exact_mps_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_exact_mps_sequence)
  function new(string name = "ctrl_in_exact_mps_sequence");
    super.new(name);
  endfunction
  virtual function void prepare();
    set_get_descriptor(8'h02, ep0_mps);
  endfunction
endclass

// Whole 128-byte configuration descriptor: 2 x 64 (FS/HS) or 16 x 8 (LS), all full
class ctrl_in_multi_mps_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_multi_mps_sequence)
  function new(string name = "ctrl_in_multi_mps_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 128);
  endfunction
endclass

class ctrl_out_exact_mps_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_exact_mps_sequence)
  function new(string name = "ctrl_out_exact_mps_sequence");
    super.new(name);
  endfunction
  virtual function void prepare();
    fill_out_data(ep0_mps, 8'h00);
    set_vendor_control_out(ep0_mps);
  endfunction
endclass

// Three full-size packets: 24 bytes at LS, 192 bytes at FS/HS
class ctrl_out_multi_mps_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_multi_mps_sequence)
  function new(string name = "ctrl_out_multi_mps_sequence");
    super.new(name);
  endfunction
  virtual function void prepare();
    fill_out_data(3 * ep0_mps, 8'h00);
    set_vendor_control_out(3 * ep0_mps);
  endfunction
endclass

class ctrl_out_zero_length_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_zero_length_sequence)
  function new(string name = "ctrl_out_zero_length_sequence");
    super.new(name);
    set_vendor_control_out(0);
    out_data = new[0];
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// ============================================================================
// Priority 3: toggle and retry scenarios
// ============================================================================
class ctrl_in_toggle_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_toggle_sequence)
  function new(string name = "ctrl_in_toggle_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 128);
  endfunction
endclass

// Three accepted OUT packets (DATA1, DATA0, DATA1) and one duplicate of the second one.
class ctrl_out_toggle_sequence extends ctrl_out_multi_pkt_sequence;
  `uvm_object_utils(ctrl_out_toggle_sequence)
  function new(string name = "ctrl_out_toggle_sequence");
    super.new(name);
    dup_after_packet = 1;
  endfunction
endclass

// The endpoint model NAKs the first IN tokens (set ep_m.nak_in_tokens in the test).
class ctrl_in_nak_retry_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_nak_retry_sequence)
  function new(string name = "ctrl_in_nak_retry_sequence");
    super.new(name);
    max_nak_retries = 6;
    min_naks_expected = 3;
  endfunction
  virtual task body();
    super.body();
    check_naks("CTRL_IN_NAK");
  endtask
endclass

// The endpoint model NAKs the first OUT data packets (set ep_m.nak_out_tokens in the test).
class ctrl_out_nak_retry_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_nak_retry_sequence)
  function new(string name = "ctrl_out_nak_retry_sequence");
    super.new(name);
    max_nak_retries = 6;
    min_naks_expected = 3;
  endfunction
  virtual task body();
    super.body();
    check_naks("CTRL_OUT_NAK");
  endtask
endclass

class ctrl_in_no_ack_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_no_ack_sequence)
  function new(string name = "ctrl_in_no_ack_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp first_rsp, second_rsp; bit gd, gn; byte unsigned a[], b[];
    send_setup_stage();
    receive_control_in_packet(PID_DATA1, 1'b0, first_rsp, gd, gn);
    if (!gd) begin `uvm_error("CTRL_NO_ACK", "First DATA1 packet not received"); return; end
    // Deliberately omit host ACK and issue the same IN token again.
    send_token_packet(PID_IN, dev_addr, 4'd0);
    get_device_response(second_rsp, gd);
    if (!gd) return;
    get_payload(first_rsp, a); get_payload(second_rsp, b);
    if (second_rsp.get_pid() != first_rsp.get_pid() || !bytes_equal(a, b))
      `uvm_error("CTRL_NO_ACK", "Device did not retransmit the unacknowledged DATA packet (same PID and payload)")
    else
      `uvm_info("CTRL_NO_ACK", "Device retransmitted DATA after missing host ACK", UVM_LOW)
    // ACK the retransmission so the endpoint can proceed, then finish the transfer.
    if (check_response_crc16(second_rsp)) send_handshake_packet(PID_ACK);
    if (a.size() >= ep0_mps && setup_wlength() > a.size())
      `uvm_info("CTRL_NO_ACK", "Transfer left open after the retry check (more data stages pending)", UVM_LOW)
    else
      send_status_out();
  endtask
endclass

class ctrl_duplicate_out_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_duplicate_out_sequence)
  function new(string name = "ctrl_duplicate_out_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned p[];
    p = new[out_data.size()]; foreach (out_data[i]) p[i] = out_data[i];
    send_setup_stage();
    send_control_out_packet(PID_DATA1, p);
    // Resend identical DATA1; device should ACK the duplicate but not deliver it twice.
    send_duplicate_out(PID_DATA1, p);
    receive_status_in();
  endtask
endclass

// ============================================================================
// Priority 4: malformed packet / STALL / abort / back-to-back scenarios
// ============================================================================
class ctrl_setup_crc_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_setup_crc_error_sequence)
  function new(string name = "ctrl_setup_crc_error_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned p[];
    get_setup_payload(p);
    send_token_packet(PID_SETUP, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA0, p, 16'h0001);       // one CRC16 bit flipped
    expect_silence("SETUP with bad CRC16");
    run_recovery_transfer();
  endtask
endclass

class ctrl_data_crc_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_data_crc_error_sequence)
  function new(string name = "ctrl_data_crc_error_sequence");
    super.new(name);
    fill_out_data(4, 8'hA0);
    set_vendor_control_out(4);
  endfunction
  virtual task body();
    byte unsigned p[];
    p = new[out_data.size()]; foreach (out_data[i]) p[i] = out_data[i];
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA1, p, 16'h0001);
    expect_silence("OUT DATA with bad CRC16");
    // Valid retry with the same PID: accepted once, toggle was not advanced.
    send_control_out_packet(PID_DATA1, p);
    receive_status_in();
  endtask
endclass

// SETUP data of the wrong length must not be ACKed (7, 0, 1, 9 and 16 bytes).
class ctrl_invalid_setup_length_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_invalid_setup_length_sequence)
  int unsigned bad_len[$] = '{7, 0, 1, 9, 16};
  function new(string name = "ctrl_invalid_setup_length_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned p[];
    foreach (bad_len[k]) begin
      p = new[bad_len[k]];
      foreach (p[i]) p[i] = (i < 8) ? setup_bytes[i] : 8'h00;
      send_token_packet(PID_SETUP, dev_addr, 4'd0);
      send_data_packet(PID_DATA0, p);
      expect_silence($sformatf("SETUP with %0d data bytes", bad_len[k]));
    end
    run_recovery_transfer();
  endtask
endclass

// Needs ep_m.stall_ep0_after_setup = 1: EP0 is halted right after the SETUP is processed.
class ctrl_stall_data_stage_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_stall_data_stage_sequence)
  function new(string name = "ctrl_stall_data_stage_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp rsp; usb_rsp_kind_e kind;
    send_setup_stage();
    host_in(4'd0, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_STALL)
      `uvm_error("CTRL_STALL_DATA", $sformatf("Expected STALL in data stage, got %s", kind.name()))
    else
      `uvm_info("CTRL_STALL_DATA", "STALL received in data stage", UVM_LOW)
    // A new SETUP clears the halt; the transfer then completes normally.
    run_recovery_transfer();
  endtask
endclass

// Needs ep_m.stall_ep0_after_setup = 1.
class ctrl_stall_status_stage_sequence extends ctrl_no_data_sequence;
  `uvm_object_utils(ctrl_stall_status_stage_sequence)
  function new(string name = "ctrl_stall_status_stage_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp rsp; usb_rsp_kind_e kind;
    send_setup_stage();
    host_in(4'd0, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_STALL)
      `uvm_error("CTRL_STALL_STATUS", $sformatf("Expected STALL in status stage, got %s", kind.name()))
    else
      `uvm_info("CTRL_STALL_STATUS", "STALL received in status stage", UVM_LOW)
    // Recovery: the same request again, now completed.
    send_setup_stage();
    receive_status_in();
  endtask
endclass

class ctrl_new_setup_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_new_setup_sequence)
  function new(string name = "ctrl_new_setup_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp rsp; usb_rsp_kind_e kind;
    // Start a Control IN transfer but leave the data and status stages unfinished.
    send_setup_stage();
    host_in(4'd0, 1'b0, 1'b1, rsp, kind);
    // A fresh SETUP must abort the previous control transfer.
    set_set_address(7'd7);
    send_setup_stage();
    receive_status_in();
  endtask
endclass

// SET_ADDRESS(5) at address 0, then GET_DESCRIPTOR at address 5.
// The test must start with dev_addr = 0 and ep_m function address 0.
class ctrl_back_to_back_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_back_to_back_sequence)
  function new(string name = "ctrl_back_to_back_sequence");
    super.new(name);
    set_set_address(7'd5);
  endfunction
  virtual task body();
    send_setup_stage();
    receive_status_in();
    dev_addr = 7'd5;
    set_get_device_descriptor();
    send_setup_stage();
    run_control_in_transfer();
  endtask
endclass


// ============================================================================
// New sequences for the planned tests
// ============================================================================

// ---- #22: status OUT ACK only after the complete DATA packet ----------------
// Case 1: the status DATA1 ZLP goes out byte by byte; tx_byte_sop must not appear
//         before the last CRC byte / rx_eop, and the ACK must follow in the window.
// Case 2: the same packet with a bad CRC16 gets no ACK; a valid retry is ACKed.
class ctrl_in_status_out_ack_timing_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_status_out_ack_timing_sequence)
  function new(string name = "ctrl_in_status_out_ack_timing_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned empty[]; empty = new[0];

    send_setup_stage();
    run_control_in_data_stage(setup_wlength());

    fork : ta_blk
      turnaround_watcher();
    join_none
    ta_check_en = 1;
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_byte(PID_DATA1, 1'b1, 1'b0);       // PID
    send_byte(8'h00,     1'b0, 1'b0);       // CRC16 byte 0
    send_byte(8'h00,     1'b0, 1'b1);       // CRC16 byte 1 with rx_eop
    send_idle(inter_packet_idle);
    expect_handshake(PID_ACK, "status OUT ACK");
    ta_check_en = 0;
    disable ta_blk;

    // Case 2: corrupt CRC16 on the status packet
    send_setup_stage();
    run_control_in_data_stage(setup_wlength());
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA1, empty, 16'h0001);
    expect_silence("status OUT with bad CRC16");
    send_status_out();
  endtask
endclass

// ---- wLength smaller than the data the function holds ------------------------
class ctrl_in_wlength_less_than_data_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_wlength_less_than_data_sequence)
  function new(string name = "ctrl_in_wlength_less_than_data_sequence");
    super.new(name);
    set_get_descriptor(8'h01, 8);
  endfunction
  virtual task body();
    byte unsigned first8[$];
    send_setup_stage();
    run_control_in_data_stage(8);
    send_status_out();
    if (in_data.size() != 8)
      `uvm_error("CTRL_WLEN", $sformatf("expected exactly 8 bytes, got %0d", in_data.size()))
    first8 = in_data;

    // Second read of the full descriptor must start again at byte 0
    set_get_descriptor(8'h01, 18);
    send_setup_stage();
    run_control_in_data_stage(18);
    send_status_out();
    if (in_data.size() != 18)
      `uvm_error("CTRL_WLEN", $sformatf("second read returned %0d bytes, expected 18", in_data.size()))
    else
      for (int i = 0; i < 8; i++)
        if (in_data[i] != first8[i])
          `uvm_error("CTRL_WLEN", $sformatf("byte %0d differs between the two reads: %02h vs %02h", i, first8[i], in_data[i]))
  endtask
endclass

// ---- tokens for another device address ---------------------------------------
// The DUT filters tokens whose ADDR != device_address (driven by ep_model; ep_q_ok no longer exists).
class ctrl_wrong_address_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_wrong_address_sequence)
  function new(string name = "ctrl_wrong_address_sequence");
    super.new(name);
  endfunction
  virtual task body();
    bit [6:0] cand[$];
    byte unsigned sp[], d[];
    get_setup_payload(sp);
    d = new[4]; foreach (d[i]) d[i] = 8'h10 + i;
    cand = '{dev_addr + 7'd1, dev_addr - 7'd1, 7'h7F};
    foreach (cand[k]) begin
      if (cand[k] == dev_addr) continue;
      send_token_packet(PID_SETUP, cand[k], 4'd0);
      send_data_packet(PID_DATA0, sp);
      expect_silence($sformatf("SETUP for addr %0d", cand[k]));
      send_token_packet(PID_IN, cand[k], 4'd0);
      expect_silence($sformatf("IN for addr %0d", cand[k]));
      send_token_packet(PID_OUT, cand[k], 4'd0);
      send_data_packet(PID_DATA1, d);
      expect_silence($sformatf("OUT for addr %0d", cand[k]));
    end
    run_recovery_transfer();
  endtask
endclass

// ---- token CRC5 error --------------------------------------------------------
class ctrl_token_crc5_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_token_crc5_error_sequence)
  function new(string name = "ctrl_token_crc5_error_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned sp[], d[];
    get_setup_payload(sp);
    d = new[4]; foreach (d[i]) d[i] = 8'h20 + i;
    send_token_packet_ex(PID_SETUP, dev_addr, 4'd0, 5'h01);
    send_data_packet(PID_DATA0, sp);
    expect_silence("SETUP token with bad CRC5 + DATA0");
    send_token_packet_ex(PID_OUT, dev_addr, 4'd0, 5'h10);
    send_data_packet(PID_DATA1, d);
    expect_silence("OUT token with bad CRC5 + DATA1");
    send_token_packet_ex(PID_IN, dev_addr, 4'd0, 5'h04);
    expect_silence("IN token with bad CRC5");
    run_recovery_transfer();
  endtask
endclass

// ---- PID check-field error ---------------------------------------------------
class ctrl_pid_check_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_pid_check_error_sequence)
  function new(string name = "ctrl_pid_check_error_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned sp[];
    bit [7:0] xors[$];
    get_setup_payload(sp);
    // 10: one check bit flipped; F0: check field equals the PID nibble; the
    // third case turns the PID byte into 00 (PID = 0000).
    xors = '{8'h10, 8'hF0, PID_SETUP};
    foreach (xors[k]) begin
      send_token_packet_ex(PID_SETUP, dev_addr, 4'd0, 5'h00, xors[k]);
      send_data_packet(PID_DATA0, sp);
      expect_silence($sformatf("SETUP token, PID byte xor %02h", xors[k]));
    end
    // Valid token, DATA packet with a broken PID check field
    send_token_packet(PID_SETUP, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA0, sp, 16'h0000, 8'h10);
    expect_silence("DATA0 with bad PID check field");
    run_recovery_transfer();
  endtask
endclass

// ---- SETUP data packet with a wrong PID --------------------------------------
class ctrl_setup_wrong_data_pid_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_setup_wrong_data_pid_sequence)
  function new(string name = "ctrl_setup_wrong_data_pid_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned sp[];
    get_setup_payload(sp);
    send_token_packet(PID_SETUP, dev_addr, 4'd0);
    send_data_packet(PID_DATA1, sp);                 // SETUP data must be DATA0
    expect_silence("SETUP followed by DATA1");
    run_recovery_transfer();
  endtask
endclass

// ---- PHY error flags ---------------------------------------------------------
class ctrl_phy_error_flag_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_phy_error_flag_sequence)
  function new(string name = "ctrl_phy_error_flag_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned sp[], tok[], d[];
    bit [3:0] flags[$];
    bit [4:0] crc5;
    string names[$];
    get_setup_payload(sp);
    d = new[4]; foreach (d[i]) d[i] = 8'h40 + i;
    flags = '{4'b1000, 4'b0100, 4'b0010, 4'b0001};
    names = '{"rx_stuff_error", "rx_sync_error", "rx_align_error", "rx_line_error"};

    // error flag on the 4th byte of the SETUP DATA0 packet
    foreach (flags[k]) begin
      send_token_packet(PID_SETUP, dev_addr, 4'd0);
      send_data_packet_ex(PID_DATA0, sp, 16'h0000, 8'h00, 0, 3, flags[k]);
      expect_silence({names[k], " in SETUP data"});
    end
    // error flag on the second byte of a SETUP token, followed by good data
    foreach (flags[k]) begin
      crc5 = calc_crc5({4'd0, dev_addr});
      tok = new[3];
      tok[0] = PID_SETUP; tok[1] = {1'b0, dev_addr}; tok[2] = {crc5, 3'b000};
      if (tg_hook()) tgt.host_token(dev_addr, 4'd0, PID_SETUP[3:0]);
      send_packet_bytes(tok, 0, 1, flags[k]);
      send_data_packet(PID_DATA0, sp);
      expect_silence({names[k], " in SETUP token"});
    end
    // error flag in the middle of an OUT data packet (after a good SETUP)
    set_vendor_control_out(4);
    fill_out_data(4, 8'h40);
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA1, d, 16'h0000, 8'h00, 0, 2, 4'b1000);
    expect_silence("rx_stuff_error in OUT data");
    send_control_out_packet(PID_DATA1, d);
    receive_status_in();
    run_recovery_transfer();
  endtask
  protected function bit tg_hook();
    return (tgt != null);
  endfunction
endclass

// ---- truncated packet (rx_active drops without rx_eop) ------------------------
class ctrl_truncated_packet_abort_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_truncated_packet_abort_sequence)
  function new(string name = "ctrl_truncated_packet_abort_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned sp[], d[];
    get_setup_payload(sp);
    d = new[8]; foreach (d[i]) d[i] = 8'h50 + i;

    // 1) SETUP DATA0 cut after PID + 3 data bytes
    send_token_packet(PID_SETUP, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA0, sp, 16'h0000, 8'h00, 4);
    expect_silence("SETUP data aborted after 4 bytes");

    // 2) valid vendor OUT SETUP, then an OUT data packet cut after PID + 2 bytes
    set_vendor_control_out(8);
    fill_out_data(8, 8'h50);
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA1, d, 16'h0000, 8'h00, 3);
    expect_silence("OUT data aborted after 3 bytes");
    send_control_out_packet(PID_DATA1, d);           // same PID: toggle was not moved
    receive_status_in();

    // 3) token cut after 2 bytes
    send_token_packet_ex(PID_IN, dev_addr, 4'd0, 5'h00, 8'h00, 2);
    expect_silence("IN token aborted after 2 bytes");

    run_recovery_transfer();
  endtask
endclass

// ---- response turnaround window ----------------------------------------------
class ctrl_response_turnaround_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_response_turnaround_sequence)
  function new(string name = "ctrl_response_turnaround_sequence");
    super.new(name);
  endfunction
  virtual task body();
    fork : ta_blk
      turnaround_watcher();
    join_none
    ta_check_en = 1;

    // control read: SETUP ACK, IN data, status ACK
    set_get_device_descriptor();
    send_setup_stage();
    run_control_in_transfer();

    // control write: SETUP ACK, OUT ACK, status IN data
    set_vendor_control_out(8);
    fill_out_data(8, 8'h60);
    send_setup_stage();
    run_control_out_transfer();

    ta_check_en = 0;
    disable ta_blk;
  endtask
endclass

// ---- late host ACK / late host data -------------------------------------------
class ctrl_host_timeout_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_host_timeout_sequence)
  int unsigned late_cycles = 0;     // 0 = pick from the speed
  function new(string name = "ctrl_host_timeout_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp r1, r2; usb_rsp_kind_e k1, k2;
    byte unsigned a[], b[], p[];
    // the DUT has certainly timed out 18 bit times (LS/FS) / 816 bit times (HS) after the packet it was waiting for
    if (late_cycles == 0) late_cycles = host_timeout_clks + host_timeout_clks / 4 + 4;

    // Part 1: the host ACK of an IN data packet arrives too late
    set_get_descriptor(8'h02, ep0_mps);            // exactly one full packet
    send_setup_stage();
    host_in(4'd0, 1'b0, 1'b1, r1, k1);
    if (k1 != RSP_DATA) begin `uvm_error("CTRL_TMO", "no DATA packet for the first IN"); return; end
    send_idle(late_cycles);
    if (tgt != null) tgt.host_late_ack();          // the model keeps the IN packet queued
    send_handshake_packet(PID_ACK);                // too late: must be ignored
    host_in(4'd0, 1'b0, 1'b1, r2, k2);
    if (k2 != RSP_DATA) begin `uvm_error("CTRL_TMO", "no DATA packet for the repeated IN"); return; end
    get_payload(r1, a); get_payload(r2, b);
    if (r1.get_pid() != r2.get_pid() || !bytes_equal(a, b))
      `uvm_error("CTRL_TMO", "late ACK was accepted: the repeated IN did not return the same PID and payload")
    else
      `uvm_info("CTRL_TMO", "late ACK ignored, same packet retransmitted", UVM_LOW)
    send_handshake_packet(PID_ACK);
    send_status_out();

    // Part 2: the DATA packet of an OUT transaction arrives too late
    set_vendor_control_out(8);
    fill_out_data(8, 8'h70);
    p = new[8]; foreach (p[i]) p[i] = out_data[i];
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_idle(late_cycles);
    send_data_packet(PID_DATA1, p);                // no live token any more: ignored
    expect_silence("OUT data after the host timeout");
    send_control_out_packet(PID_DATA1, p);         // proper retry
    receive_status_in();
  endtask
endclass

// ---- SOF between control transactions (FS / HS) ---------------------------------
class ctrl_sof_interleave_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_sof_interleave_sequence)
  function new(string name = "ctrl_sof_interleave_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 192);
  endfunction
  virtual task body();
    phy_rsp rsp; bit got, nak;
    int unsigned total, plen;
    bit [7:0] pid;
    bit [10:0] frame;
    byte unsigned pl[];
    if (spd() == 2'b00) begin
      `uvm_info("CTRL_SOF", "SOF is not sent at low speed; test skipped", UVM_LOW)
      return;
    end
    frame = 11'd100; total = 0; pid = PID_DATA1;
    send_setup_stage();
    forever begin
      send_sof_packet(frame); frame++;
      expect_silence("SOF");
      receive_control_in_packet(pid, 1'b1, rsp, got, nak);
      if (!got) return;
      get_payload(rsp, pl); plen = pl.size(); total += plen;
      send_sof_packet(frame); frame++;
      expect_silence("SOF");
      if (plen < ep0_mps || total >= setup_wlength()) break;
      pid = (pid == PID_DATA1) ? PID_DATA0 : PID_DATA1;
    end
    send_status_out();
  endtask
endclass

// ---- control read interleaved with interrupt polls -------------------------------
// The test configures interrupt IN endpoint 1. The sequence queues two payloads on it.
class ctrl_intr_interleave_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_intr_interleave_sequence)
  function new(string name = "ctrl_intr_interleave_sequence");
    super.new(name);
    set_get_descriptor(8'h02, 192);
  endfunction
  virtual task body();
    byte unsigned pa[], pb[], pl[];
    phy_rsp rsp; usb_rsp_kind_e kind; bit got, nak;
    int unsigned total, plen, k, n;
    bit [7:0] pid;
    n = (intr_mps() < 8) ? intr_mps() : 8;
    usb_make_pattern(pa, n, 8'hA0);
    usb_make_pattern(pb, n, 8'hB0);
    if (tgt == null) begin `uvm_error("CTRL_INTLV", "tgt bridge not set"); return; end
    tgt.host_in_data(4'd1, pa);
    tgt.host_in_data(4'd1, pb);

    total = 0; k = 0; pid = PID_DATA1;
    send_setup_stage();
    forever begin
      receive_control_in_packet(pid, 1'b1, rsp, got, nak);
      if (!got) return;
      get_payload(rsp, pl); plen = pl.size(); total += plen;
      // interrupt poll on EP1 between control transactions
      host_in(4'd1, 1'b1, 1'b1, rsp, kind);
      case (k)
        0: check_data_rsp("CTRL_INTLV EP1 poll 1", rsp, kind, PID_DATA0, pa);
        1: check_data_rsp("CTRL_INTLV EP1 poll 2", rsp, kind, PID_DATA1, pb);
        default: if (kind != RSP_NAK)
                   `uvm_error("CTRL_INTLV", $sformatf("EP1 poll %0d: expected NAK, got %s", k + 1, kind.name()))
      endcase
      k++;
      if (plen < ep0_mps || total >= setup_wlength()) break;
      pid = (pid == PID_DATA1) ? PID_DATA0 : PID_DATA1;
    end
    send_status_out();
  endtask
endclass

// ---- reset in the middle of a transfer ----------------------------------------
// Needs a writable rst_n (see USB_VIF_RST_N in usb_seq_common.sv).
class ctrl_reset_mid_transfer_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_reset_mid_transfer_sequence)
  function new(string name = "ctrl_reset_mid_transfer_sequence");
    super.new(name);
  endfunction
  virtual task body();
    phy_rsp rsp; usb_rsp_kind_e kind;
    byte unsigned d[];

    // Case A: reset while the host ACK of an IN data packet is pending
    send_setup_stage();
    host_in(4'd0, 1'b0, 1'b1, rsp, kind);
    pulse_reset();
    flush_responses();
    run_recovery_transfer();       // first data packet after reset must be DATA1 again

    // Case B: reset in the middle of an OUT data packet
    set_vendor_control_out(8);
    fill_out_data(8, 8'h80);
    d = new[8]; foreach (d[i]) d[i] = out_data[i];
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    send_data_packet_ex(PID_DATA1, d, 16'h0000, 8'h00, 5);   // stops mid-packet
    pulse_reset();
    flush_responses();
    exp_out.delete();              // anything sent before the reset is gone
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// ---- HS control OUT with PING and NYET -------------------------------------------
// The test configures EP0 with a 128-byte buffer (two packets) so that the second
// packet is answered NYET and the next PING gets NAK until the buffer is drained.
class ctrl_out_hs_ping_nyet_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_hs_ping_nyet_sequence)
  function new(string name = "ctrl_out_hs_ping_nyet_sequence");
    super.new(name);
  endfunction
  protected task do_ping(input bit [7:0] exp_pid, input string tag);
    phy_rsp rsp; bit got;
    send_token_packet(PID_PING, dev_addr, 4'd0);
    get_device_response(rsp, got);
    if (!got) return;
    if (rsp.bytes.size() != 1 || rsp.get_pid() != exp_pid)
      `uvm_error("CTRL_PING", $sformatf("%s: expected handshake %02h, got %02h", tag, exp_pid, rsp.get_pid()))
  endtask
  virtual task body();
    byte unsigned p1[], p2[], p3[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    if (spd() != 2'b10) begin
      `uvm_info("CTRL_PING", "PING / NYET exist only at high speed; test skipped", UVM_LOW)
      return;
    end
    usb_make_pattern(p1, 64, 8'h00);
    usb_make_pattern(p2, 64, 8'h40);
    usb_make_pattern(p3, 64, 8'h80);
    fill_out_data(192, 8'h00);
    set_vendor_control_out(192);
    send_setup_stage();

    host_out(4'd0, PID_DATA1, p1, 1'b1, rsp, kind);
    if (kind != RSP_ACK) `uvm_error("CTRL_PING", $sformatf("packet 1: expected ACK, got %s", kind.name()))
    host_out(4'd0, PID_DATA0, p2, 1'b1, rsp, kind);
    if (kind != RSP_NYET) `uvm_error("CTRL_PING", $sformatf("packet 2: expected NYET (data accepted, no room for another), got %s", kind.name()))

    do_ping(PID_NAK, "PING with a full buffer");
    if (tgt != null) tgt.host_drain_out(4'd0);     // the application empties the buffer
    do_ping(PID_ACK, "PING after the buffer was drained");

    host_out(4'd0, PID_DATA1, p3, 1'b1, rsp, kind);
    if (kind != RSP_ACK && kind != RSP_NYET)
      `uvm_error("CTRL_PING", $sformatf("packet 3: expected ACK or NYET, got %s", kind.name()))
    receive_status_in();
  endtask
endclass

// ---- CRC16 of control IN data --------------------------------------------------
// Several payload patterns are preloaded one at a time; each is read back with a
// vendor IN request. The CRC bytes are checked against the TB model and against the
// independent spec check (residual 800D). For the 18-byte device descriptor the bytes
// on the wire are also compared with the known value: CRC16 = 54 F7.
class ctrl_in_crc16_check_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_crc16_check_sequence)
  function new(string name = "ctrl_in_crc16_check_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned pat[$][];
    byte unsigned p[], ref_desc[];
    int unsigned n;

    // device descriptor reference vector (FS/HS device: bMaxPacketSize0 = 64)
    if (spd() != 2'b00) begin
      set_get_device_descriptor();
      send_setup_stage();
      run_control_in_data_stage(18);
      send_status_out();
      if (last_in_rsp != null && last_in_rsp.bytes.size() == 21) begin
        n = last_in_rsp.bytes.size();
        if (last_in_rsp.bytes[n-2] != 8'h54 || last_in_rsp.bytes[n-1] != 8'hF7)
          `uvm_error("CTRL_CRC16", $sformatf("device descriptor CRC16 on the wire is %02h %02h, expected 54 F7",
                                              last_in_rsp.bytes[n-2], last_in_rsp.bytes[n-1]))
        else
          `uvm_info("CTRL_CRC16", "device descriptor CRC16 = 54 F7 as required", UVM_LOW)
      end
      else
        `uvm_error("CTRL_CRC16", "device descriptor packet was not a single 18-byte DATA packet")
    end

    // other patterns
    pat.delete();
    usb_make_pattern(p, 1, 8'h5A);                      pat.push_back(p);
    usb_make_pattern(p, 8, 8'h00, 8'h00);               pat.push_back(p);
    usb_make_pattern(p, 8, 8'hFF, 8'h00);               pat.push_back(p);
    usb_make_pattern(p, ep0_mps, 8'h00, 8'h01);         pat.push_back(p);
    p = new[0];                                         pat.push_back(p);   // ZLP, CRC 00 00

    if (tgt == null) begin `uvm_error("CTRL_CRC16", "tgt bridge not set"); return; end
    foreach (pat[k]) begin
      tgt.host_in_data(4'd0, pat[k]);
      set_vendor_control_in(ep0_mps);                   // host asks for more than the preloaded data
      send_setup_stage();
      run_control_in_data_stage(setup_wlength());
      send_status_out();
      p = new[in_data.size()]; foreach (p[i]) p[i] = in_data[i];
      if (!bytes_equal(p, pat[k]))
        `uvm_error("CTRL_CRC16", $sformatf("pattern %0d: received %0d bytes, sent %0d, data differs", k, p.size(), pat[k].size()))
    end
  endtask
endclass

// ---- OUT data with the wrong first DATA PID --------------------------------------
class ctrl_out_wrong_toggle_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_wrong_toggle_sequence)
  function new(string name = "ctrl_out_wrong_toggle_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned p[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    p = new[out_data.size()]; foreach (out_data[i]) p[i] = out_data[i];
    send_setup_stage();
    // first data packet after SETUP must be DATA1; send DATA0
    host_out(4'd0, PID_DATA0, p, 1'b1, rsp, kind);
    if (kind != RSP_ACK)
      `uvm_error("CTRL_WTOG", $sformatf("wrong-PID packet: expected ACK (discarded), got %s", kind.name()))
    // the correct packet is then accepted once
    send_control_out_packet(PID_DATA1, p);
    receive_status_in();
  endtask
endclass

// ---- OUT data packet longer than the EP0 MPS -------------------------------------
class ctrl_out_oversize_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_oversize_sequence)
  function new(string name = "ctrl_out_oversize_sequence");
    super.new(name);
  endfunction
  virtual task body();
    byte unsigned big[];
    phy_rsp rsp; bit got;
    usb_make_pattern(big, ep0_mps + 1, 8'h00);
    set_vendor_control_out(ep0_mps + 1);
    send_setup_stage();
    send_token_packet(PID_OUT, dev_addr, 4'd0);
    if (tgt != null) tgt.host_corrupt_data();      // the DUT drops it: the endpoint model must not count it as a packet
    send_data_packet(PID_DATA1, big);
    response_timeout_cycles = response_timeout;
    wait_optional_response(rsp, got);
    if (got && rsp.bytes.size() == 1 && rsp.get_pid() == PID_ACK)
      `uvm_error("CTRL_OVERSIZE", "DUT ACKed an OUT packet longer than the EP0 MPS")
    else if (got)
      `uvm_warning("CTRL_OVERSIZE", $sformatf("DUT answered the oversized packet with PID %02h (policy to confirm)", rsp.get_pid()))
    else
      `uvm_info("CTRL_OVERSIZE", "oversized packet got no handshake", UVM_LOW)
    // recovery: a short vendor OUT transfer
    set_vendor_control_out(8);
    fill_out_data(8, 8'h90);
    exp_out.delete();
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// ============================================================================
// Timing edge cases (USB 2.0 7.1.18, 8.7.2)
// ============================================================================

// ---- host timeout edge: DATA / ACK just inside and just past the device timeout ---------------
// The device waits 16 .. 18 bit times (LS/FS) or 736 .. 816 bit times (HS) for the packet it expects.
//   inside the lower limit : the packet must be accepted
//   past the upper limit   : the packet must be ignored (the device has given up)
// The edge_margin clocks (+EDGE_MARGIN=n, default 6) keep the test away from the grey zone between the limits.
class ctrl_host_timeout_edge_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_host_timeout_edge_sequence)
  function new(string name = "ctrl_host_timeout_edge_sequence"); super.new(name); endfunction

  protected task edge_out_transfer(input bit in_time, input byte unsigned base);
    byte unsigned p[];
    set_vendor_control_out(8);
    fill_out_data(8, base);
    p = new[8]; foreach (p[i]) p[i] = out_data[i];
    send_setup_stage();
    edge_out_data(4'd0, PID_DATA1, p, in_time);
    if (in_time) begin
      expect_handshake(PID_ACK, "OUT DATA just inside the device timeout");
      exp_out.push_back(p);
    end
    else begin
      expect_silence("OUT DATA after the upper device timeout");
      send_control_out_packet(PID_DATA1, p);                  // proper retry
    end
    receive_status_in();
  endtask

  virtual task body();
    phy_rsp r1, r2, r3; usb_rsp_kind_e k1, k2, k3;
    byte unsigned a[], b[];

    // ---- IN data stage, host ACK just inside the timeout: accepted, the next IN returns the next packet
    set_get_descriptor(8'h02, 2 * ep0_mps);
    send_setup_stage();
    edge_in_ack(4'd0, 1'b1, r1, k1);
    if (k1 != RSP_DATA) begin `uvm_error("CTRL_EDGE", "no DATA packet for the first IN"); return; end
    host_in(4'd0, 1'b1, 1'b1, r2, k2);
    if (k2 != RSP_DATA) begin `uvm_error("CTRL_EDGE", "no DATA packet for the second IN"); return; end
    get_payload(r1, a); get_payload(r2, b);
    if (r2.get_pid() == r1.get_pid() || bytes_equal(a, b))
      `uvm_error("CTRL_EDGE", "the host ACK sent just inside the device timeout was ignored: the next IN returned the same packet")
    send_status_out();

    // ---- IN data stage, host ACK after the upper limit: ignored, the packet is sent again
    set_get_descriptor(8'h02, 2 * ep0_mps);
    send_setup_stage();
    edge_in_ack(4'd0, 1'b0, r1, k1);
    if (k1 != RSP_DATA) begin `uvm_error("CTRL_EDGE", "no DATA packet for the first IN"); return; end
    host_in(4'd0, 1'b1, 1'b1, r2, k2);
    if (k2 != RSP_DATA) begin `uvm_error("CTRL_EDGE", "no DATA packet for the repeated IN"); return; end
    get_payload(r1, a); get_payload(r2, b);
    if (r2.get_pid() != r1.get_pid() || !bytes_equal(a, b))
      `uvm_error("CTRL_EDGE", "the host ACK sent after the upper device timeout was accepted: the repeated IN did not return the same packet")
    host_in(4'd0, 1'b1, 1'b1, r3, k3);                         // the second packet of the data stage
    if (k3 != RSP_DATA || r3.get_pid() == r2.get_pid())
      `uvm_error("CTRL_EDGE", "no new DATA packet after the retransmission was ACKed")
    send_status_out();

    // ---- OUT data stage: DATA just inside / after the timeout that follows the OUT token
    edge_out_transfer(1'b1, 8'h50);
    edge_out_transfer(1'b0, 8'h60);
  endtask
endclass

// ---- smallest and largest legal host gap ---------------------------------------------------------
// One IN transfer and one OUT transfer with every host gap at the spec minimum (LS/FS 2 bit times, HS 88 for host after
// host, HS 8 after a DUT packet) or just under the spec maximum (LS/FS 7.5 bit times, HS 192).  The DUT must complete both.
class ctrl_gap_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_gap_sequence)
  function new(string name = "ctrl_gap_sequence"); super.new(name); endfunction
  virtual task body();
    set_get_descriptor(8'h02, 2 * ep0_mps);
    send_setup_stage();
    run_control_in_transfer();
    set_vendor_control_out(8);
    fill_out_data(8, 8'h30);
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

class ctrl_min_gap_sequence extends ctrl_gap_sequence;
  `uvm_object_utils(ctrl_min_gap_sequence)
  function new(string name = "ctrl_min_gap_sequence"); super.new(name); gap_mode = GAP_MIN; endfunction
endclass

class ctrl_max_gap_sequence extends ctrl_gap_sequence;
  `uvm_object_utils(ctrl_max_gap_sequence)
  function new(string name = "ctrl_max_gap_sequence"); super.new(name); gap_mode = GAP_MAX; endfunction
endclass

// ---- PHY back-pressure on the DUT TX path --------------------------------------------------------
// tx_byte_ready is held low for extra clocks after every accepted byte (random per byte), like a PHY that needs
// more time for stuffed bits.  The DUT must hold tx_byte / tx_byte_valid stable and deliver complete, correct packets.
//   phase 1: up to 2 bit times of extra stall per byte (bit stuffing)
//   phase 2: up to one whole byte time of extra stall per byte
class ctrl_phy_backpressure_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_phy_backpressure_sequence)
  function new(string name = "ctrl_phy_backpressure_sequence"); super.new(name); endfunction
  virtual task body();
    int unsigned ph[2];
    ph[0] = (clks_per_bit_x8 / 4 < 2) ? 2 : clks_per_bit_x8 / 4;     // 2 bit times
    ph[1] = (clks_per_bit_x8     < 4) ? 4 : clks_per_bit_x8;         // 1 byte time
    foreach (ph[i]) begin
      stall_set(ph[i]);
      set_get_descriptor(8'h02, 2 * ep0_mps);
      send_setup_stage();
      run_control_in_transfer();
      stall_restore();
    end
  endtask
endclass

// ---- HS: NYET and PING responses inside the high-speed window, with every host gap --------------
// Runs the PING / NYET flow three times (typical, smallest and largest host gap) with the response-time
// watcher on, so each ACK / NYET / NAK has to start 1 .. 24 clocks (8 .. 192 bit times) after the host packet.
class ctrl_hs_nyet_ping_timing_sequence extends ctrl_out_hs_ping_nyet_sequence;
  `uvm_object_utils(ctrl_hs_nyet_ping_timing_sequence)
  function new(string name = "ctrl_hs_nyet_ping_timing_sequence"); super.new(name); endfunction
  virtual task body();
    if (spd() != 2'b10) begin
      `uvm_info("CTRL_PING", "PING / NYET exist only at high speed; test skipped", UVM_LOW)
      return;
    end
    fork : ta_hs
      turnaround_watcher();
    join_none
    ta_check_en = 1;
    for (int i = 0; i < 3; i++) begin
      gap_mode = (i == 0) ? GAP_TYP : (i == 1) ? GAP_MIN : GAP_MAX;
      timing_init();
      super.body();
      if (tgt != null) tgt.host_drain_out(4'd0);               // the application empties the buffer for the next pass
    end
    ta_check_en = 0;
    disable ta_hs;
  endtask
endclass

// ============================================================================
// Round 9: status stage, STALL, SETUP retry and endpoint-zero maximum packet size
// (USB 2.0 8.5.3, 8.5.3.1, 8.5.3.3, 8.5.3.4, 8.5.1, 5.5.3)
// ============================================================================

// ---- control write: the status IN is NAKed while the function is busy, then the zero-length packet (Table 8-7) ------
// The test makes the endpoint model NAK the first 3 IN tokens of EP0; the data stage has no IN token.
class ctrl_status_in_nak_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_status_in_nak_sequence)
  function new(string name = "ctrl_status_in_nak_sequence");
    super.new(name);
    max_nak_retries = 6;
    min_naks_expected = 3;
  endfunction
  virtual task body();
    super.body();                       // SETUP, OUT data stage, status IN (receive_status_in retries after a NAK)
    check_naks("CTRL_STATUS_NAK");
  endtask
endclass

// ---- control read: the status OUT (zero-length DATA1) is NAKed while the function is busy, then ACKed -----------------
// The test makes the endpoint model NAK the first 3 OUT tokens of EP0; a control read has no other OUT token.
class ctrl_status_out_nak_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_status_out_nak_sequence)
  function new(string name = "ctrl_status_out_nak_sequence");
    super.new(name);
    max_nak_retries = 6;
    min_naks_expected = 3;
  endfunction
  virtual task body();
    byte unsigned empty[];
    phy_rsp rsp; usb_rsp_kind_e kind;
    int unsigned tries;
    empty = new[0];
    send_setup_stage();
    run_control_in_data_stage(setup_wlength());
    tries = 0;
    forever begin
      host_out(4'd0, PID_DATA1, empty, 1'b1, rsp, kind);      // host_out counts the NAKs
      if (kind == RSP_ACK) break;
      if (kind == RSP_NAK && tries < max_nak_retries) begin tries++; continue; end
      `uvm_error("CTRL_STATUS_NAK", $sformatf("status OUT: expected NAK or ACK, got %s", kind.name()))
      break;
    end
    check_naks("CTRL_STATUS_NAK");
  endtask
endclass

// ---- the status zero-length packet is repeated while the host does not ACK it (8.5.3.1) -----------------------------
class ctrl_status_zlp_repeat_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_status_zlp_repeat_sequence)
  int unsigned repeats = 2;             // IN tokens that are answered without an ACK
  function new(string name = "ctrl_status_zlp_repeat_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp rsp; bit gd, gn;
    send_setup_stage();
    run_control_out_data_stage();
    for (int unsigned i = 0; i < repeats; i++) begin
      receive_control_in_packet(PID_DATA1, 1'b0, rsp, gd, gn);   // no ACK
      if (!gd) begin `uvm_error("CTRL_STATUS_REPEAT", $sformatf("status ZLP %0d not received", i)); return; end
      if (rsp.bytes.size() != 3)
        `uvm_error("CTRL_STATUS_REPEAT", $sformatf("status packet %0d is not a zero-length DATA1 (%0d bytes on the wire)", i, rsp.bytes.size()))
    end
    receive_status_in();                                          // the last one is ACKed
  endtask
endclass

// ---- control read: the ACK of the last data packet is lost, the status OUT follows (8.5.3.3) -------------------------
// The device must take the status OUT as proof that the host got the data: it ACKs the OUT (no data is sent again).
class ctrl_last_in_ack_lost_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_last_in_ack_lost_sequence)
  function new(string name = "ctrl_last_in_ack_lost_sequence");
    super.new(name);
    set_get_descriptor(8'h01, 8);       // 8 bytes: one packet, the last of the data stage
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_in_data_stage(setup_wlength(), 0, 1'b1);   // the first (and last) packet is not ACKed
    send_status_out();                                     // status OUT: ACK expected
    run_recovery_transfer();                               // the endpoint still works
  endtask
endclass

// ---- a protocol STALL lasts until the next SETUP (8.5.3.4) -----------------------------------------------------------
// The test makes the endpoint model halt EP0 after the SETUP. Every IN and OUT is answered STALL until a new SETUP.
class ctrl_stall_until_setup_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_stall_until_setup_sequence)
  function new(string name = "ctrl_stall_until_setup_sequence"); super.new(name); endfunction
  protected task stall_in(input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    host_in(4'd0, 1'b0, 1'b1, rsp, kind);
    if (kind != RSP_STALL) `uvm_error(tag, $sformatf("IN: expected STALL, got %s", kind.name()))
  endtask
  protected task stall_out(input bit [7:0] pid, input string tag);
    phy_rsp rsp; usb_rsp_kind_e kind;
    byte unsigned d[];
    usb_make_pattern(d, 8, 8'h60);
    host_out(4'd0, pid, d, 1'b1, rsp, kind);
    if (kind != RSP_STALL) `uvm_error(tag, $sformatf("OUT: expected STALL, got %s", kind.name()))
  endtask
  virtual task body();
    send_setup_stage();
    stall_in ("CTRL_STALL_HOLD IN 1");
    stall_in ("CTRL_STALL_HOLD IN 2");
    stall_out(PID_DATA1, "CTRL_STALL_HOLD OUT DATA1");
    stall_out(PID_DATA0, "CTRL_STALL_HOLD OUT DATA0");
    stall_in ("CTRL_STALL_HOLD IN 3 (after the OUTs)");
    run_recovery_transfer();            // a new SETUP ends the STALL
  endtask
endclass

// ---- HS control read: the status stage starts with PING (8.5.1, 8.5.3.1) --------------------------------------------------
// NAK while the endpoint has no room, ACK when it has; then the zero-length OUT is ACKed.
class ctrl_hs_status_ping_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_hs_status_ping_sequence)
  function new(string name = "ctrl_hs_status_ping_sequence"); super.new(name); endfunction
  protected task ping_expect(input usb_rsp_kind_e exp, input string tag);
    phy_rsp rsp; bit got; usb_rsp_kind_e kind;
    send_token_packet(PID_PING, dev_addr, 4'd0);
    get_device_response(rsp, got);
    kind = got ? classify(rsp) : RSP_NONE;
    if (kind != exp) `uvm_error(tag, $sformatf("PING: expected %s, got %s", exp.name(), kind.name()))
  endtask
  virtual task body();
    if (spd() != 2'b10) begin
      `uvm_info("CTRL_PING", "PING exists only at high speed; test skipped", UVM_LOW)
      return;
    end
    send_setup_stage();
    run_control_in_data_stage(setup_wlength());
    if (tgt != null) tgt.host_force_space(0);               // the endpoint is still busy with the request
    ping_expect(RSP_NAK, "CTRL_STATUS_PING busy 1");
    ping_expect(RSP_NAK, "CTRL_STATUS_PING busy 2");
    if (tgt != null) tgt.host_force_space(-1);              // ready
    ping_expect(RSP_ACK, "CTRL_STATUS_PING ready");
    send_status_out();                                      // zero-length OUT: ACK
  endtask
endclass

// ---- the same SETUP twice (the SETUP ACK was lost, 8.5.3 / 8.6.4) --------------------------------------------------------
// Control read and then control write. The device must ACK the repeated SETUP and carry on with a normal transfer.
class ctrl_setup_retry_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_setup_retry_sequence)
  function new(string name = "ctrl_setup_retry_sequence"); super.new(name); endfunction
  virtual task body();
    set_get_device_descriptor();
    send_setup_stage();
    send_setup_stage();                 // identical SETUP again
    run_control_in_transfer();
    fill_out_data(8, 8'h70);
    set_vendor_control_out(8);
    send_setup_stage();
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// ---- endpoint-zero maximum packet size 8 / 16 / 32 (5.5.3): the test sets mps_override ----------------------------------
// GET_DESCRIPTOR(configuration) of 40 bytes, then a vendor request that writes 40 bytes, both in packets of that size.
class ctrl_mps_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_mps_sequence)
  function new(string name = "ctrl_mps_sequence"); super.new(name); endfunction
  virtual task body();
    if (mps_override != 0) ep0_mps = mps_override;
    set_get_descriptor(8'h02, 40);
    send_setup_stage();
    run_control_in_transfer();
    fill_out_data(40, 8'h10);
    set_vendor_control_out(40);
    out_pkt_size = 0;                   // packets of ep0_mps
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass
