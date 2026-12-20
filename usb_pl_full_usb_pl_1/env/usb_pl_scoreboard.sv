//==============================================================================
// usb_pl_scoreboard.sv  --  UVM device-side scoreboard for protocol_layer_top
//
// Thin UVM wrapper around usb_pl_sb_core (pure SV, cycle based reference checker).
// The scoreboard samples BOTH interfaces every clock (it does not depend on the
// monitors' analysis ports) and runs the core, which
//   * re-assembles every host packet (rx_*) and every DUT packet (tx_*),
//   * decodes them with its own CRC5 / CRC16 / PID code,
//   * predicts the legal DUT answers from the USB 2.0 rules (chapter 8) and the
//     endpoint-side inputs (endpoint_stalled, space / data available, nyet, ...),
//   * compares: handshake kind, DATA PID / toggle, payload, CRC16, length,
//     turnaround time, silence on bad / foreign packets, SETUP / OUT delivery,
//     in_transaction_ack_valid, payload_request, underrun, X / Z on outputs.
// Every violation is reported as UVM_ERROR with a rule ID (SB_xxx).
// The rule list with the USB 2.0 section of each rule is in the verification guide, section 9
//
// Run time knobs (plusargs)
//   +SB_OFF=1               disable the scoreboard
//   +SB_VERBOSE=1           print every host / DUT packet as it is decoded
//   +SB_OUT_DELIVERY=1      also check payload_out_* delivery (alias +CHECK_OUT_DELIVERY=1)
//   +SB_SETUP_DELIVERY=0    do not check setup_data delivery
//   +SB_STRICT_SETUP=0      allow NAK / STALL as answer to SETUP (default: ACK only)
//   +SB_AUTO_ZLP=0          a ZLP status stage that the DUT creates by itself is an error
//   +SB_ADDR_VALID_MODE=1   device_addr_valid low  => only address 0 is accepted
//   +SB_CHECK_STIM=0        do not self-check the PHY stimulus (rx_active tail, sop/eop ...)
//   +SB_MAX_MSGS=n          max messages per rule id (default 20)
//   +SB_DRAIN=n             clocks to wait at end of test for pending responses (default 3000)
//   +SB_CLK_MHZ=f           protocol-layer clock in MHz (default 60 = UTMI 8-bit); sets all windows
//   +SB_TA_<LS|FS|HS>_<MIN|MAX>=n    override one response window in clocks (rx_eop -> tx_byte_sop)
//   +SB_MPS_IN_<ep>=n / +SB_MPS_OUT_<ep>=n   endpoint maximum packet size (default: speed limit)
//==============================================================================

`uvm_analysis_imp_decl(_sb_phy)
`uvm_analysis_imp_decl(_sb_ep)

// core with UVM reporting
class usb_pl_sb_core_uvm extends usb_pl_sb_core;
  uvm_component owner;

  virtual function void report(int sev, string id, string msg);
    case (sev)
      0:       owner.uvm_report_error(id, msg, UVM_NONE);
      1:       owner.uvm_report_warning(id, msg, UVM_NONE);
      default: owner.uvm_report_info(id, msg, UVM_LOW);
    endcase
  endfunction
endclass

class usb_pl_scoreboard extends uvm_scoreboard;

  `uvm_component_utils(usb_pl_scoreboard)

  // analysis ports kept for compatibility with the environment (counters only)
  uvm_analysis_imp_sb_phy #(phy_tx, usb_pl_scoreboard) phy_imp;
  uvm_analysis_imp_sb_ep  #(ep_tx,  usb_pl_scoreboard) ep_imp;
  int unsigned phy_count, ep_count;

  virtual phy_if phy_vif;
  virtual ep_if  ep_vif;
  usb_pl_sb_core_uvm core;

  bit          sb_off;
  bit          draining;
  int unsigned drain_max = 3000;

  function new(string name = "usb_pl_scoreboard", uvm_component parent);
    super.new(name, parent);
    phy_imp = new("phy_imp", this);
    ep_imp  = new("ep_imp", this);
  endfunction

  virtual function void write_sb_phy(phy_tx t);
    phy_count++;
  endfunction

  virtual function void write_sb_ep(ep_tx t);
    ep_count++;
  endfunction

  //----------------------------------------------------------------------------
  virtual function void build_phase(uvm_phase phase);
    int v;
    string s;
    super.build_phase(phase);
    if (!uvm_config_db#(virtual phy_if)::get(this, "", "phy_vif", phy_vif))
      `uvm_fatal(get_type_name(), "virtual interface 'phy_vif' not found (set by usb_pl_env)")
    if (!uvm_config_db#(virtual ep_if)::get(this, "", "ep_vif", ep_vif))
      `uvm_fatal(get_type_name(), "virtual interface 'ep_vif' not found (set by usb_pl_env)")

    core = new();
    core.owner = this;

    if ($value$plusargs("SB_OFF=%d", v))            sb_off = (v != 0);
    if ($value$plusargs("SB_VERBOSE=%d", v))        core.verbose = (v != 0);
    if ($value$plusargs("SB_OUT_DELIVERY=%d", v))   core.enable_out_delivery = (v != 0);
    if ($value$plusargs("CHECK_OUT_DELIVERY=%d", v)) core.enable_out_delivery = (v != 0);
    if ($value$plusargs("SB_SETUP_DELIVERY=%d", v)) core.enable_setup_delivery = (v != 0);
    if ($value$plusargs("SB_STRICT_SETUP=%d", v))   core.strict_setup_ack = (v != 0);
    if ($value$plusargs("SB_AUTO_ZLP=%d", v))       core.allow_auto_zlp = (v != 0);
    if ($value$plusargs("SB_ADDR_VALID_MODE=%d", v)) core.addr_valid_mode = v;
    if ($value$plusargs("SB_CHECK_STIM=%d", v))     core.check_stimulus = (v != 0);
    if ($value$plusargs("SB_MAX_MSGS=%d", v))       core.max_msgs = v;
    if ($value$plusargs("SB_DRAIN=%d", v))          drain_max = v;
    if ($value$plusargs("SB_SLACK=%d", v))          core.slack = v;
    for (int e = 0; e < 16; e++) begin
      s = $sformatf("SB_MPS_IN_%0d=%%d", e);  if ($value$plusargs(s, v)) core.mps_in[e]  = v;
      s = $sformatf("SB_MPS_OUT_%0d=%%d", e); if ($value$plusargs(s, v)) core.mps_out[e] = v;
    end
  endfunction



  // The clock frequency is published by the top (phy_if.clk_mhz); the windows follow it.  Run at the start of
  // run_phase because the top sets the value in an initial block.
  protected task apply_timing();
    int unsigned v;
    if (phy_vif.clk_mhz <= 0.0) wait (phy_vif.clk_mhz > 0.0);
    core.set_clock_mhz(phy_vif.clk_mhz);
    // +SB_CLK_MHZ overrides the clock of the checker only (normally not needed)
    begin
      real mhz;
      if ($value$plusargs("SB_CLK_MHZ=%f", mhz)) core.set_clock_mhz(mhz);
    end
    // response windows, clocks from the host rx_eop to the first DUT byte
    if ($value$plusargs("SB_TA_LS_MIN=%d", v)) core.ta_min[SB_LS] = v;
    if ($value$plusargs("SB_TA_LS_MAX=%d", v)) core.ta_max[SB_LS] = v;
    if ($value$plusargs("SB_TA_FS_MIN=%d", v)) core.ta_min[SB_FS] = v;
    if ($value$plusargs("SB_TA_FS_MAX=%d", v)) core.ta_max[SB_FS] = v;
    if ($value$plusargs("SB_TA_HS_MIN=%d", v)) core.ta_min[SB_HS] = v;
    if ($value$plusargs("SB_TA_HS_MAX=%d", v)) core.ta_max[SB_HS] = v;
      `uvm_info(get_type_name(), $sformatf(
      "device-side checker %s at %0.1f MHz: turnaround windows [clk] LS %0d..%0d  FS %0d..%0d  HS %0d..%0d, OUT delivery check %s",
      sb_off ? "DISABLED" : "enabled", core.clk_mhz,
      core.ta_min[SB_LS], core.ta_max[SB_LS], core.ta_min[SB_FS], core.ta_max[SB_FS],
      core.ta_min[SB_HS], core.ta_max[SB_HS], core.enable_out_delivery ? "ON" : "off (+SB_OUT_DELIVERY=1)"), UVM_LOW)
  endtask

  //----------------------------------------------------------------------------
  // one core step per clock; all inputs are sampled just before the clock edge
  virtual task run_phase(uvm_phase phase);
    if (sb_off) return;
    apply_timing();
    forever begin
      @(phy_vif.mon_cb);
      core.rst_n          = phy_vif.rst_n;
      core.speed          = phy_vif.mon_cb.speed;
      // host -> DUT
      core.rx_active      = phy_vif.mon_cb.rx_active;
      core.rx_sop         = phy_vif.mon_cb.rx_sop;
      core.rx_eop         = phy_vif.mon_cb.rx_eop;
      core.rx_byte        = phy_vif.mon_cb.rx_byte;
      core.rx_byte_valid  = phy_vif.mon_cb.rx_byte_valid;
      core.rx_err         = {phy_vif.mon_cb.rx_stuff_error, phy_vif.mon_cb.rx_sync_error,
                             phy_vif.mon_cb.rx_align_error, phy_vif.mon_cb.rx_line_error};
      // DUT -> PHY
      core.tx_valid       = phy_vif.mon_cb.tx_byte_valid;
      core.tx_ready       = phy_vif.mon_cb.tx_byte_ready;
      core.tx_sop         = phy_vif.mon_cb.tx_byte_sop;
      core.tx_eop         = phy_vif.mon_cb.tx_byte_eop;
      core.tx_byte        = phy_vif.mon_cb.tx_byte;
      core.force_bitstuff_err = phy_vif.mon_cb.force_bitstuff_err;
      core.x_tx           = $isunknown({phy_vif.mon_cb.tx_byte_valid, phy_vif.mon_cb.tx_byte_sop,
                                        phy_vif.mon_cb.tx_byte_eop, phy_vif.mon_cb.tx_byte,
                                        phy_vif.mon_cb.force_bitstuff_err});
      // endpoint side inputs of the DUT
      core.tt             = ep_vif.mon_cb.transaction_type;
      core.stalled        = ep_vif.mon_cb.endpoint_stalled;
      core.space          = ep_vif.mon_cb.endpoint_space_available;
      core.avail          = ep_vif.mon_cb.endpoint_data_available;
      core.nyet           = ep_vif.mon_cb.endpoint_nyet;
      core.send_zlp       = ep_vif.mon_cb.send_zlp;
      core.underrun       = ep_vif.mon_cb.endpoint_underrun;
      core.tpf            = ep_vif.mon_cb.transaction_per_frame;
      core.dev_addr       = ep_vif.mon_cb.device_address;
      core.dev_addr_valid = ep_vif.mon_cb.device_addr_valid;
      core.tclr           = ep_vif.mon_cb.endpoint_toggle_clr;
      core.en             = ep_vif.mon_cb.endpoint_enable;
      core.payload_in       = ep_vif.mon_cb.payload_in;
      core.payload_in_valid = ep_vif.mon_cb.payload_in_valid;
      core.payload_in_last  = ep_vif.mon_cb.payload_in_last;
      // DUT -> endpoint side
      core.payload_request = ep_vif.mon_cb.payload_request;
      core.payload_ready   = ep_vif.mon_cb.payload_ready;
      core.ack_valid       = ep_vif.mon_cb.in_transaction_ack_valid;
      core.ep_addr         = ep_vif.mon_cb.endpoint_address;
      core.pout            = ep_vif.mon_cb.payload_out;
      core.pout_last       = ep_vif.mon_cb.payload_out_last;
      core.pout_valid      = ep_vif.mon_cb.payload_out_valid;
      core.sdata           = ep_vif.mon_cb.setup_data;
      core.setup_valid     = ep_vif.mon_cb.setup_valid;
      core.setup_last      = ep_vif.mon_cb.setup_last;
      core.x_ep            = $isunknown({ep_vif.mon_cb.payload_request, ep_vif.mon_cb.payload_ready,
                                         ep_vif.mon_cb.in_transaction_ack_valid, ep_vif.mon_cb.setup_valid,
                                         ep_vif.mon_cb.payload_out_valid});
      core.step();
    end
  endtask

  // keep the test alive while a response / delivery is still in flight
  virtual function void phase_ready_to_end(uvm_phase phase);
    if (sb_off || phase.get_name() != "run") return;
    if (core.busy() && !draining) begin
      draining = 1;
      phase.raise_objection(this, "scoreboard waits for pending DUT activity");
      fork
        begin
          int unsigned n = 0;
          while (core.busy() && n < drain_max) begin
            @(phy_vif.mon_cb);
            n++;
          end
          phase.drop_objection(this, "scoreboard drained");
        end
      join_none
    end
  endfunction

  virtual function void check_phase(uvm_phase phase);
    super.check_phase(phase);
    if (!sb_off) core.finish();
  endfunction

  virtual function void report_phase(uvm_phase phase);
    super.report_phase(phase);
    if (sb_off) return;
    `uvm_info(get_type_name(), {"rule statistics", core.summary()}, UVM_LOW)
    if (core.n_err == 0)
      `uvm_info(get_type_name(), $sformatf("SCOREBOARD PASSED (%0d warnings)", core.n_warn), UVM_LOW)
    else
      `uvm_info(get_type_name(), $sformatf("SCOREBOARD FAILED: %0d errors, %0d warnings", core.n_err, core.n_warn), UVM_NONE)
  endfunction

endclass
