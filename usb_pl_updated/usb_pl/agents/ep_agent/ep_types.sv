`ifndef EP_TYPES_SV
`define EP_TYPES_SV

// Endpoint transfer type, encoded as bmAttributes[1:0] (USB 2.0 spec 9.6.6)
typedef enum bit [1:0] {EP_CTRL = 2'b00, EP_ISO = 2'b01, EP_BULK = 2'b10, EP_INT = 2'b11} ep_type_e;

// Lower PID nibble (USB 2.0 spec Table 8-1)
typedef enum bit [3:0] {
  PID_OUT   = 4'b0001, PID_IN    = 4'b1001, PID_SOF  = 4'b0101, PID_SETUP = 4'b1101,
  PID_DATA0 = 4'b0011, PID_DATA1 = 4'b1011, PID_DATA2= 4'b0111, PID_MDATA = 4'b1111,
  PID_ACK   = 4'b0010, PID_NAK   = 4'b1010, PID_STALL= 4'b1110, PID_NYET  = 4'b0110,
  PID_PING  = 4'b0100
} usb_pid_e;

// One packet seen at the endpoint boundary
class ep_pkt extends uvm_object;
  `uvm_object_utils(ep_pkt)
  bit [3:0]  ep;
  bit        is_in;          // 1: device-to-host (IN) data, 0: host-to-device (OUT/SETUP)
  bit        is_setup;
  bit [3:0]  pid;            // DATA0 / DATA1 / DATA2 / MDATA
  bit [7:0]  data[$];
  time       t;

  function new(string name = "ep_pkt");
    super.new(name);
  endfunction

  function string convert2string();
    string s;
    s = $sformatf("ep=%0d %s%s pid=%04b len=%0d data=", ep, is_in ? "IN" : "OUT",
                  is_setup ? "(SETUP)" : "", pid, data.size());
    foreach (data[i]) if (i < 16) s = {s, $sformatf("%02h ", data[i])};
    if (data.size() > 16) s = {s, "..."};
    return s;
  endfunction
endclass

// State of one endpoint in one direction
class ep_ctx extends uvm_object;
  `uvm_object_utils(ep_ctx)
  bit          init;                 // endpoint initialised (configured)
  ep_type_e    typ = EP_BULK;
  int unsigned mps   = 64;           // wMaxPacketSize[10:0]
  int unsigned depth = 1024;         // OUT buffer capacity in bytes (implementation model)
  int unsigned hs_transactions = 1;  // HS periodic endpoint transactions per microframe (1..3)
  bit          halted;               // Halt feature (spec 9.4.5, 8.5.3.4)
  bit          toggle;               // non-iso DATA0/DATA1 sequencing state
  int unsigned iso_txn_index;        // HS high-bandwidth isochronous transaction index
  ep_pkt       q[$];                 // OUT: received, not yet consumed. IN: queued by the application
  int unsigned used;                 // OUT bytes currently held

  function new(string name = "ep_ctx");
    super.new(name);
  endfunction

  function void clear_runtime();     // bus/hardware reset: toggle=DATA0, not halted, buffers empty
    halted = 0; toggle = 0; iso_txn_index = 0; q.delete(); used = 0;
  endfunction
endclass

`endif


