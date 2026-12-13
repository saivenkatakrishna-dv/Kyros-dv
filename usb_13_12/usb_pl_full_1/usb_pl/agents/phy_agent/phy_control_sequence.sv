// USB 2.0 Control Transfer sequence library
// Requires: phy_tx.sv, phy_rsp.sv, phy_sqr.sv and usb_packet_sequence
// from the existing PHY sequence package. Include this file AFTER
// phy_sequence (which defines usb_packet_sequence and packet helpers).
//
// Scope: byte-level PHY BFM; PID, CRC5 and CRC16 are included in rx_byte.
// Endpoint data must be preloaded/configured in the Endpoint Model for IN tests.

class usb_control_base_sequence extends usb_packet_sequence;
  `uvm_object_utils(usb_control_base_sequence)

  bit [6:0] dev_addr = 7'd0;
  bit [3:0] ep_num   = 4'd0;
  int unsigned ep0_mps = 64;
  int unsigned max_nak_retries = 3;
  int unsigned response_timeout = 1000;
  byte unsigned setup_bytes[8];
  byte unsigned out_data[];

  function new(string name="usb_control_base_sequence");
    super.new(name);
    set_get_device_descriptor();
  endfunction

  function void set_get_device_descriptor();
    setup_bytes[0]=8'h80; setup_bytes[1]=8'h06;
    setup_bytes[2]=8'h00; setup_bytes[3]=8'h01;
    setup_bytes[4]=8'h00; setup_bytes[5]=8'h00;
    setup_bytes[6]=8'h12; setup_bytes[7]=8'h00; // wLength=18
  endfunction

  function void set_set_address(bit [6:0] address);
    setup_bytes[0]=8'h00; setup_bytes[1]=8'h05;
    setup_bytes[2]={1'b0,address}; setup_bytes[3]=8'h00;
    setup_bytes[4]=8'h00; setup_bytes[5]=8'h00;
    setup_bytes[6]=8'h00; setup_bytes[7]=8'h00;
  endfunction

  function void set_vendor_control_out(int unsigned length);
    setup_bytes[0]=8'h40; setup_bytes[1]=8'h55;
    setup_bytes[2]=8'h00; setup_bytes[3]=8'h00;
    setup_bytes[4]=8'h00; setup_bytes[5]=8'h00;
    setup_bytes[6]=length[7:0]; setup_bytes[7]=length[15:8];
  endfunction

  function int unsigned setup_wlength();
    return {setup_bytes[7],setup_bytes[6]};
  endfunction

  function bit setup_is_in();
    return setup_bytes[0][7];
  endfunction

  protected task get_device_response(output phy_rsp rsp, output bit got);
    response_timeout_cycles = response_timeout;
    wait_device_response(rsp,got);
  endtask

  // Negative tests use this helper: absence of a response is expected and
  // must not be reported as a UVM_ERROR by the generic timeout helper.
  protected task wait_optional_response(output phy_rsp rsp, output bit got);
    got=0; rsp=null;
    fork : OPTIONAL_RESPONSE_WAIT
      begin p_sequencer.response_fifo.get(rsp); got=1; end
      begin repeat(response_timeout) @(posedge p_sequencer.vif.clk); end
    join_any
    disable OPTIONAL_RESPONSE_WAIT;
  endtask

  protected task expect_handshake(input bit [7:0] expected_pid,
                                  input string context_name);
    phy_rsp rsp; bit got;
    get_device_response(rsp,got);
    if (!got) return;
    if (rsp.bytes.size()!=1 || rsp.get_pid()!=expected_pid)
      `uvm_error("CTRL_HS",$sformatf("%s: expected handshake %02h, got %02h (%0d bytes)",
                    context_name,expected_pid,rsp.get_pid(),rsp.bytes.size()))
  endtask

  protected task send_setup_stage();
    byte unsigned p[];
    phy_rsp rsp; bit got;
    if (ep_num!=0) begin
      `uvm_error("CTRL_SETUP","Control transfers must use endpoint zero")
      return;
    end
    p=new[8];
    foreach(setup_bytes[i]) p[i]=setup_bytes[i];
    send_token_packet(PID_SETUP,dev_addr,4'd0);
    send_data_packet(PID_DATA0,p);
    get_device_response(rsp,got);
    if (!got) return;
    if (rsp.bytes.size()!=1 || rsp.get_pid()!=PID_ACK)
      `uvm_error("CTRL_SETUP",$sformatf("SETUP expected ACK, got PID=%02h bytes=%0d",rsp.get_pid(),rsp.bytes.size()))
    else
      `uvm_info("CTRL_SETUP","SETUP stage ACK received",UVM_LOW)
  endtask

  // One control IN data packet. NAK retries the same IN token. A valid DATA
  // packet is ACKed unless send_host_ack is 0 (used by no-ACK retry test).
  protected task receive_control_in_packet(
      input bit [7:0] expected_pid,
      input bit send_host_ack,
      output phy_rsp data_rsp,
      output bit got_data,
      output bit got_nak);
    bit got; int unsigned retries;
    got_data=0; got_nak=0; data_rsp=null; retries=0;
    forever begin
      send_token_packet(PID_IN,dev_addr,4'd0);
      get_device_response(data_rsp,got);
      if (!got) return;
      if (data_rsp.bytes.size()==1 && data_rsp.get_pid()==PID_NAK) begin
        got_nak=1;
        if (retries>=max_nak_retries) begin
          `uvm_error("CTRL_IN","IN remained NAK after retry limit")
          return;
        end
        retries++;
        continue;
      end
      if (data_rsp.bytes.size()==1 && data_rsp.get_pid()==PID_STALL) begin
        `uvm_info("CTRL_IN","Device returned STALL",UVM_LOW)
        return;
      end
      if (!is_data_pid(data_rsp.get_pid())) begin
        `uvm_error("CTRL_IN",$sformatf("Expected DATA packet, got PID %02h",data_rsp.get_pid()))
        return;
      end
      if (!check_response_crc16(data_rsp)) begin
        `uvm_error("CTRL_IN","DATA packet CRC16 invalid; host ACK suppressed")
        return;
      end
      if (data_rsp.get_pid()!=expected_pid) begin
        `uvm_error("CTRL_IN",$sformatf("Toggle mismatch: expected %02h got %02h",expected_pid,data_rsp.get_pid()))
        return;
      end
      got_data=1;
      if (send_host_ack) send_handshake_packet(PID_ACK);
      return;
    end
  endtask

  protected task send_control_out_packet(input bit [7:0] data_pid,
                                          input byte unsigned packet_data[]);
    phy_rsp rsp; bit got; int unsigned retries;
    retries=0;
    forever begin
      send_token_packet(PID_OUT,dev_addr,4'd0);
      send_data_packet(data_pid,packet_data);
      get_device_response(rsp,got);
      if (!got) return;
      if (rsp.bytes.size()==1 && rsp.get_pid()==PID_ACK) return;
      if (rsp.bytes.size()==1 && rsp.get_pid()==PID_NAK && retries<max_nak_retries) begin
        retries++;
        continue; // retry identical DATA PID and payload
      end
      `uvm_error("CTRL_OUT",$sformatf("OUT packet expected ACK, got PID=%02h",rsp.get_pid()))
      return;
    end
  endtask

  protected task send_status_out();
    byte unsigned empty[]; empty=new[0];
    send_token_packet(PID_OUT,dev_addr,4'd0);
    send_data_packet(PID_DATA1,empty);
    expect_handshake(PID_ACK,"Control IN status OUT");
  endtask

  protected task receive_status_in();
    phy_rsp rsp; bit got,got_data,got_nak;
    receive_control_in_packet(PID_DATA1,1'b0,rsp,got_data,got_nak);
    if (!got_data) begin
      `uvm_error("CTRL_STATUS","Expected DATA1 ZLP in IN status stage")
      return;
    end
    if (rsp.bytes.size()!=3) begin
      `uvm_error("CTRL_STATUS",$sformatf("Status DATA1 must be ZLP; received %0d total bytes",rsp.bytes.size()))
      return;
    end
    send_handshake_packet(PID_ACK);
    `uvm_info("CTRL_STATUS","IN status DATA1 ZLP received and ACKed",UVM_LOW)
  endtask

  protected task run_control_in_data_stage(input int unsigned requested_length,
                                           input int unsigned stop_after_packets=0,
                                           input bit suppress_first_ack=0);
    phy_rsp rsp; bit got_data,got_nak;
    int unsigned total,packets,plen;
    bit [7:0] pid;
    total=0; packets=0; pid=PID_DATA1;
    while (total<requested_length) begin
      receive_control_in_packet(pid,!(suppress_first_ack && packets==0),rsp,got_data,got_nak);
      if (!got_data) begin
        `uvm_error("CTRL_IN","IN data stage did not return a valid DATA packet")
        return;
      end
      plen=rsp.bytes.size()-3; // PID + payload + CRC16
      total+=plen; packets++;
      if (stop_after_packets!=0 && packets>=stop_after_packets) return;
      // A short packet, including a ZLP, terminates the data stage.
      if (plen<ep0_mps) break;
      pid=(pid==PID_DATA1)?PID_DATA0:PID_DATA1;
    end
    `uvm_info("CTRL_IN",$sformatf("IN data stage complete: payload=%0d packets=%0d requested=%0d",total,packets,requested_length),UVM_LOW)
  endtask

  protected task run_control_out_data_stage();
    int unsigned length,offset,chunk;
    byte unsigned packet_data[];
    bit [7:0] pid;
    length=out_data.size(); offset=0; pid=PID_DATA1;
    if (length!=setup_wlength())
      `uvm_warning("CTRL_OUT",$sformatf("out_data length %0d differs from SETUP wLength %0d",length,setup_wlength()))
    while (offset<length) begin
      chunk=(length-offset>ep0_mps)?ep0_mps:(length-offset);
      packet_data=new[chunk];
      for (int i=0;i<chunk;i++) packet_data[i]=out_data[offset+i];
      send_control_out_packet(pid,packet_data);
      offset+=chunk;
      pid=(pid==PID_DATA1)?PID_DATA0:PID_DATA1;
    end
  endtask

  protected task run_control_in_transfer();
    int unsigned requested;
    requested=setup_wlength();
    if (requested==0) begin
      `uvm_error("CTRL_IN","IN data transfer requested with wLength=0; this is a no-data request")
      return;
    end
    run_control_in_data_stage(requested);
    send_status_out();
  endtask

  protected task run_control_out_transfer();
    if (setup_wlength()==0) begin
      `uvm_info("CTRL_OUT","wLength=0: no DATA stage; proceeding to IN status",UVM_LOW)
    end
    else run_control_out_data_stage();
    receive_status_in();
  endtask
endclass

// Priority 1: basic functional transfers
class ctrl_no_data_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_no_data_sequence)
  function new(string name="ctrl_no_data_sequence"); super.new(name); set_set_address(7'd5); endfunction
  virtual task body(); send_setup_stage(); receive_status_in(); endtask
endclass

class ctrl_in_basic_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_basic_sequence)
  function new(string name="ctrl_in_basic_sequence"); super.new(name); endfunction
  virtual task body(); send_setup_stage(); run_control_in_transfer(); endtask
endclass

class ctrl_out_basic_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_basic_sequence)
  function new(string name="ctrl_out_basic_sequence"); super.new(name); out_data=new[8]; foreach(out_data[i]) out_data[i]=8'h30+i; set_vendor_control_out(8); endfunction
  virtual task body(); send_setup_stage(); run_control_out_transfer(); endtask
endclass
/*
class ctrl_in_multi_pkt_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_multi_pkt_sequence)
  function new(string name="ctrl_in_multi_pkt_sequence"); super.new(name); ep0_mps=8; setup_bytes[6]=8'd24; setup_bytes[7]=0; endfunction
endclass
*/
class ctrl_in_multi_pkt_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_multi_pkt_sequence)

  function new(string name="ctrl_in_multi_pkt_sequence");
    super.new(name);

    // GET_DESCRIPTOR(Configuration, index 0)
    setup_bytes[0] = 8'h80;
    setup_bytes[1] = 8'h06;
    setup_bytes[2] = 8'h00;
    setup_bytes[3] = 8'h02;

    // Request 128 bytes
    setup_bytes[4] = 8'h00;
    setup_bytes[5] = 8'h00;
    setup_bytes[6] = 8'h80;
    setup_bytes[7] = 8'h00;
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

class ctrl_out_multi_pkt_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_multi_pkt_sequence)
  function new(string name="ctrl_out_multi_pkt_sequence"); super.new(name); ep0_mps=8; out_data=new[24]; foreach(out_data[i]) out_data[i]=i; set_vendor_control_out(24); endfunction
endclass

// Priority 2: length, short packet and ZLP scenarios
class ctrl_in_short_pkt_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_short_pkt_sequence)
  function new(string name="ctrl_in_short_pkt_sequence"); 
  	super.new(name); 
	setup_bytes[6]=8'd32; 
	setup_bytes[7]=0; 
  endfunction

endclass

class ctrl_in_zlp_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_zlp_sequence)
  function new(string name="ctrl_in_zlp_sequence"); super.new(name); ep0_mps=8; setup_bytes[6]=8'd16; setup_bytes[7]=0; endfunction
endclass

class ctrl_in_exact_mps_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_exact_mps_sequence)
  function new(string name="ctrl_in_exact_mps_sequence"); super.new(name); setup_bytes[6]=ep0_mps[7:0]; setup_bytes[7]=0; endfunction
endclass

class ctrl_in_multi_mps_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_multi_mps_sequence)
  function new(string name="ctrl_in_multi_mps_sequence"); super.new(name); setup_bytes[6]=8'd128; setup_bytes[7]=0; endfunction
endclass

class ctrl_out_exact_mps_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_exact_mps_sequence)
  function new(string name="ctrl_out_exact_mps_sequence"); super.new(name); out_data=new[64]; foreach(out_data[i]) out_data[i]=i; set_vendor_control_out(64); endfunction
endclass

class ctrl_out_multi_mps_sequence extends ctrl_out_multi_pkt_sequence;
  `uvm_object_utils(ctrl_out_multi_mps_sequence)
  function new(string name="ctrl_out_multi_mps_sequence"); super.new(name); endfunction
endclass

class ctrl_out_zero_length_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_out_zero_length_sequence)
  function new(string name="ctrl_out_zero_length_sequence");
    super.new(name);
    set_vendor_control_out(0);
    out_data = new[0];
  endfunction
  virtual task body();
    send_setup_stage();
    run_control_out_transfer();
  endtask
endclass

// Priority 3: toggle and retry scenarios
class ctrl_in_toggle_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_toggle_sequence)
  function new(string name="ctrl_in_toggle_sequence"); super.new(name); setup_bytes[6]=8'd128; setup_bytes[7]=0; endfunction
endclass

class ctrl_out_toggle_sequence extends ctrl_out_multi_pkt_sequence;
  `uvm_object_utils(ctrl_out_toggle_sequence)
  function new(string name="ctrl_out_toggle_sequence"); super.new(name); endfunction
endclass

class ctrl_in_nak_retry_sequence extends ctrl_in_basic_sequence;
  `uvm_object_utils(ctrl_in_nak_retry_sequence)
  function new(string name="ctrl_in_nak_retry_sequence"); super.new(name); max_nak_retries=5; endfunction
endclass

class ctrl_out_nak_retry_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_out_nak_retry_sequence)
  function new(string name="ctrl_out_nak_retry_sequence"); super.new(name); max_nak_retries=5; endfunction
endclass

class ctrl_in_no_ack_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_in_no_ack_sequence)
  function new(string name="ctrl_in_no_ack_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp first_rsp,second_rsp; bit gd,gn; byte unsigned empty[];
    send_setup_stage();
    receive_control_in_packet(PID_DATA1,1'b0,first_rsp,gd,gn);
    if (!gd) begin `uvm_error("CTRL_NO_ACK","First DATA1 packet not received"); return; end
    // Deliberately omit host ACK and issue the same IN token again.
    send_token_packet(PID_IN,dev_addr,4'd0); get_device_response(second_rsp,gd);
    if (!gd) return;
    if (second_rsp.get_pid()!=first_rsp.get_pid() || second_rsp.bytes.size()!=first_rsp.bytes.size())
      `uvm_error("CTRL_NO_ACK","Device did not retransmit the unacknowledged DATA packet")
    else `uvm_info("CTRL_NO_ACK","Device retransmitted DATA after missing host ACK",UVM_LOW)
    // ACK the retransmission so the endpoint can proceed. This focused test
    // intentionally ends here; a separate normal transfer test checks status.
    if (check_response_crc16(second_rsp)) send_handshake_packet(PID_ACK);
  endtask
endclass

class ctrl_duplicate_out_sequence extends ctrl_out_basic_sequence;
  `uvm_object_utils(ctrl_duplicate_out_sequence)
  function new(string name="ctrl_duplicate_out_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[]; phy_rsp rsp; bit got;
    p=new[out_data.size()]; foreach(out_data[i]) p[i]=out_data[i];
    send_setup_stage();
    send_control_out_packet(PID_DATA1,p);
    // Resend identical DATA1; device should ACK duplicate but not deliver twice.
    send_token_packet(PID_OUT,dev_addr,4'd0); send_data_packet(PID_DATA1,p);
    get_device_response(rsp,got);
    if (got && (rsp.bytes.size()!=1 || rsp.get_pid()!=PID_ACK))
      `uvm_error("CTRL_DUP_OUT","Expected ACK for duplicate OUT DATA packet")
    receive_status_in();
  endtask
endclass

// Priority 4: malformed packet / STALL / abort / back-to-back scenarios
class ctrl_setup_crc_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_setup_crc_error_sequence)
  function new(string name="ctrl_setup_crc_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[]; phy_rsp rsp; bit got; bit [15:0] crc;
    p=new[8]; foreach(setup_bytes[i]) p[i]=setup_bytes[i];
    send_token_packet(PID_SETUP,dev_addr,4'd0);
    send_byte(PID_DATA0,1,0); foreach(p[i]) send_byte(p[i],0,0);
    crc=calc_crc16(p); send_byte(crc[7:0]^8'h01,0,0); send_byte(crc[15:8],0,1); send_idle(inter_packet_idle);
    wait_optional_response(rsp,got);
    if (got && rsp.get_pid()==PID_ACK) `uvm_error("CTRL_SETUP_CRC","DUT ACKed SETUP with corrupted CRC16")
    else `uvm_info("CTRL_SETUP_CRC","Corrupted SETUP was not ACKed",UVM_LOW)
  endtask
endclass

class ctrl_data_crc_error_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_data_crc_error_sequence)
  function new(string name="ctrl_data_crc_error_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[]; phy_rsp rsp; bit got; bit [15:0] crc;
    send_setup_stage(); p=new[4]; foreach(p[i]) p[i]=8'hA0+i;
    send_token_packet(PID_OUT,dev_addr,4'd0); send_byte(PID_DATA1,1,0);
    foreach(p[i]) send_byte(p[i],0,0); crc=calc_crc16(p);
    send_byte(crc[7:0]^8'h01,0,0); send_byte(crc[15:8],0,1); send_idle(inter_packet_idle);
    wait_optional_response(rsp,got);
    if (got && rsp.get_pid()==PID_ACK) `uvm_error("CTRL_DATA_CRC","DUT ACKed OUT DATA with corrupted CRC16")
    else `uvm_info("CTRL_DATA_CRC","Corrupted OUT DATA was not ACKed",UVM_LOW)
  endtask
endclass

class ctrl_invalid_setup_length_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_invalid_setup_length_sequence)
  function new(string name="ctrl_invalid_setup_length_sequence"); super.new(name); endfunction
  virtual task body();
    byte unsigned p[]; phy_rsp rsp; bit got;
    p=new[7]; for(int i=0;i<7;i++) p[i]=setup_bytes[i];
    send_token_packet(PID_SETUP,dev_addr,4'd0); send_data_packet(PID_DATA0,p);
    wait_optional_response(rsp,got);
    if (got && rsp.get_pid()==PID_ACK) `uvm_error("CTRL_SETUP_LEN","DUT ACKed malformed 7-byte SETUP")
    else `uvm_info("CTRL_SETUP_LEN","Malformed SETUP length was not ACKed",UVM_LOW)
  endtask
endclass

// STALL tests require the endpoint model/DUT request configuration to force STALL.
class ctrl_stall_data_stage_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_stall_data_stage_sequence)
  function new(string name="ctrl_stall_data_stage_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp rsp; bit got;
    send_setup_stage();
    send_token_packet(PID_IN,dev_addr,4'd0); get_device_response(rsp,got);
    if (!got) return;
    if (rsp.bytes.size()!=1 || rsp.get_pid()!=PID_STALL)
      `uvm_error("CTRL_STALL_DATA",$sformatf("Expected STALL in data stage, got PID=%02h",rsp.get_pid()))
    else `uvm_info("CTRL_STALL_DATA","STALL received in data stage",UVM_LOW)
  endtask
endclass
class ctrl_stall_status_stage_sequence extends ctrl_no_data_sequence;
  `uvm_object_utils(ctrl_stall_status_stage_sequence)
  function new(string name="ctrl_stall_status_stage_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp rsp; bit got;
    send_setup_stage();
    send_token_packet(PID_IN,dev_addr,4'd0); get_device_response(rsp,got);
    if (!got) return;
    if (rsp.bytes.size()!=1 || rsp.get_pid()!=PID_STALL)
      `uvm_error("CTRL_STALL_STATUS",$sformatf("Expected STALL in status stage, got PID=%02h",rsp.get_pid()))
    else `uvm_info("CTRL_STALL_STATUS","STALL received in status stage",UVM_LOW)
  endtask
endclass

class ctrl_new_setup_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_new_setup_sequence)
  function new(string name="ctrl_new_setup_sequence"); super.new(name); endfunction
  virtual task body();
    phy_rsp rsp; bit got; byte unsigned p[];
    // Start a Control IN transfer but intentionally do not finish its data/status stages.
    send_setup_stage(); send_token_packet(PID_IN,dev_addr,4'd0); get_device_response(rsp,got);
    // A fresh SETUP must abort/reset the previous control transfer.
    setup_bytes[0]=8'h00; setup_bytes[1]=8'h05; setup_bytes[2]=8'h07;
    setup_bytes[3]=0; setup_bytes[4]=0; setup_bytes[5]=0; setup_bytes[6]=0; setup_bytes[7]=0;
    send_setup_stage(); receive_status_in();
  endtask
endclass

class ctrl_back_to_back_sequence extends usb_control_base_sequence;
  `uvm_object_utils(ctrl_back_to_back_sequence)
  function new(string name="ctrl_back_to_back_sequence"); super.new(name); endfunction
  virtual task body();
    send_setup_stage(); receive_status_in();
    dev_addr=7'd5; set_get_device_descriptor(); send_setup_stage(); run_control_in_transfer();
  endtask
endclass


