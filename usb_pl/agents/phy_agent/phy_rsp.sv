class phy_rsp extends uvm_sequence_item;
  `uvm_object_utils(phy_rsp)

  byte unsigned bytes[$];
  real          end_ns;      // simulation time (ns) of the clock edge that carried tx_byte_eop

  function new(string name="phy_rsp");
    super.new(name);
  endfunction

  function bit [7:0] get_pid();
    if (bytes.size()==0) return 8'h00;
    return bytes[0];
  endfunction

  function string convert2string();
    string s;
    s=$sformatf("DUT response (%0d bytes):",bytes.size());
    foreach(bytes[i]) s={s,$sformatf(" %02h",bytes[i])};
    return s;
  endfunction
endclass
