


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
    - rx_eop is asserted with the final byte of a packet.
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

  // Number of byte-clock idle cycles inserted after each packet.
  // This is a PHY-BFM timing setting, not a USB bus-time calculation.
  int unsigned inter_packet_idle = 2;

  function new(string name = "usb_packet_sequence");
    super.new(name);
  endfunction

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

    token_data = {ep_num, dev_addr};
    crc5       = calc_crc5(token_data);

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
    send_byte(pid, 1'b1, 1'b1);
    send_idle(inter_packet_idle);
  endtask

  // SOF packet: PID + 11-bit frame number + CRC5.
  protected task send_sof_packet(input bit [10:0] frame_number);
    bit [4:0] crc5;
    bit [7:0] sof_byte0;
    bit [7:0] sof_byte1;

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

    fork : WAIT_RESPONSE
      begin
        p_sequencer.response_fifo.get(rsp);
        got_response = 1;
      end
      begin
        repeat (response_timeout_cycles)
          @(posedge p_sequencer.vif.clk);
        timeout_expired = 1;
      end
    join_any
    disable WAIT_RESPONSE;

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

- PHY driver: drives each phy_tx item onto phy_if with the correct cycle
  timing and idle behavior.
- PHY monitor: reconstructs packets from DUT TX and host RX byte streams.
- Response handling: after OUT/SETUP, observe device ACK/NAK/STALL;
  after IN, observe DATA/NAK/STALL and send host ACK only after valid DATA.
- Endpoint configuration: enforce endpoint type, direction, speed and
  maximum packet size.
- DATA toggle tracking: select DATA0/DATA1 according to endpoint state;
  SETUP always uses DATA0, and the control data stage starts with DATA1.
- PING eligibility: check High-Speed and a supported control/bulk OUT
  endpoint before sending PING.
- SOF scheduling: generate SOF at the required frame/microframe interval.
- CRC validation: compare the CRC helper functions against known USB 2.0
  reference vectors or a trusted independent model.
- PHY contract: confirm whether the DUT expects PID included in rx_byte,
  and confirm exact SOP/EOP and rx_active timing from the RTL interface.

*/
