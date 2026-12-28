//==============================================================================
// usb_pl_cov.sv  --  USB 2.0 functional coverage for protocol_layer_top
//
// Pure SystemVerilog covergroups.  The collector is a sb_cov_base (declared in
// usb_pl_sb_core.sv); the scoreboard core calls its hooks when it has decoded a
// host packet, a DUT answer, a toggle event ... so the coverage sees exactly what
// the checker sees and needs no extra sampling logic or analysis port.
//
// What is covered (USB 2.0 reference in brackets)
//   cg_host_pkt     every PID the host can send x speed, and the kind of damage (CRC, PID check, length,
//                   PHY error flags, abort, missing SOP)                                    [8.3, 8.4]
//   cg_host_gap     gap before a host packet: below / at the minimum, typical, near the maximum, ambiguous
//                   zone, dead; host after host and host after a DUT packet, every speed    [7.1.18, 7.1.19]
//   cg_host_ack     host ACK of IN data: on time, at the limit, ambiguous, late, missing    [8.5.4, 7.1.19]
//   cg_in_cond      IN answer x endpoint condition (stalled / data / ZLP / none) x speed x type  [8.4.6.1, 8.5.2]
//   cg_in_data      IN DATA: PID x payload class (ZLP, 1, short, MPS-1, MPS) x speed x type x underrun [5.x, 8.6]
//   cg_hs_iso       HS isochronous IN: transactions per microframe x DATA PID               [5.9.2]
//   cg_out_cond     OUT / SETUP answer x condition (stalled / no space / NYET / ok) x speed x type [8.4.6.2, 8.5.3]
//   cg_out_data     OUT DATA PID x payload class x speed x type, duplicate (toggle mismatch), oversize
//   cg_ping         PING answers (HS)                                                       [8.5.1]
//   cg_resp_time    turnaround time of the DUT answer: below / at the minimum ... above the maximum [7.1.18]
//   cg_toggle       toggle events: IN / OUT flip, SETUP reset, ClearFeature(HALT) reset, retry [8.6, 9.4.5]
//   cg_ctrl_seq     control transfer stages on EP0 (SETUP, data stage IN / OUT, status stage, aborts) [8.5.3, 5.5]
//   cg_ignored      packets the DUT must ignore: wrong address, disabled endpoint, bad token, DATA without token,
//                   late DATA, corrupt DATA, PING at LS/FS                                  [8.3.5, 8.6.4]
//   cg_sof          SOF frame numbers, speed, SOF between the token and the DATA of a transaction [8.4.3]
//   cg_reset        reset while the DUT is idle / receiving / transmitting / waiting for a DATA or ACK
//   cg_tx_phy       DUT packet length, PHY back-pressure (tx_byte_ready low), underrun, abort
//   cg_token        token address / endpoint number (all 16) x direction x endpoint enabled x address match   [8.3.2, 8.3.1]
//   cg_xfer_type    transfer type (control / bulk / interrupt / isochronous) x transaction x speed x outcome  [5.5 - 5.8, 8.5]
//   cg_pid_seq      data PID sequence per endpoint: alternate 0->1 / 1->0, repeat after a missing ACK / NAK   [8.6]
//   cg_txn_seq      what follows what on the bus: IN / OUT / SETUP / PING / SOF  previous x current          [8.5]
//
// Instances use option.per_instance = 1 and the names above, so IMC shows one line per group.
// Cross bins that USB 2.0 forbids (low-speed bulk / isochronous, NYET at LS/FS, DATA2 outside HS isochronous,
// handshakes on isochronous ...) are ignore_bins and do not count against the percentage.
//==============================================================================

typedef enum int {R_NONE = 0, R_ACK, R_NAK, R_STALL, R_NYET, R_DATA0, R_DATA1, R_DATA2, R_MDATA} sb_rsp_e;

typedef enum int {CS_NONE = 0, CS_SETUP, CS_IN_DATA, CS_IN_ZLP, CS_OUT_DATA, CS_OUT_ZLP, CS_NAK, CS_STALL} sb_cs_e;

class usb_pl_cov extends sb_cov_base;

  // ------------------------------------------------------------------ helpers
  // 0 below min, 1 at min, 2 low, 3 mid, 4 high, 5 at max, 6 above max
  function int win_bucket(longint unsigned d, int unsigned mn, int unsigned mx);
    int unsigned q;
    if (d < mn)  return 0;
    if (d == mn) return 1;
    if (d > mx)  return 6;
    if (d == mx) return 5;
    q = (mx > mn) ? (mx - mn) / 4 : 0;
    if (d <= mn + q) return 2;
    if (d >= mx - q) return 4;
    return 3;
  endfunction

  // 0 ZLP, 1 one byte, 2 short, 3 MPS-1, 4 MPS, 5 above MPS
  function int pl_class(int unsigned n, int unsigned mps);
    if (n == 0)   return 0;
    if (n > mps)  return 5;
    if (n == mps) return 4;
    if (n == 1)   return 1;
    if (n + 1 == mps) return 3;
    return 2;
  endfunction

  function int ep_class(bit [3:0] ep);
    if (ep == 0)  return 0;
    if (ep == 1)  return 1;
    if (ep == 15) return 3;
    return 2;
  endfunction

  function int spi(bit [1:0] s);
    return (s == 2'b10) ? 2 : ((s == 2'b00) ? 0 : 1);   // phy speed encoding: 00 LS, 01 FS, 10 HS
  endfunction

  // ------------------------------------------------------------------ cg_host_pkt
  covergroup cg_host_pkt with function sample(bit [3:0] pid, int sp, int dmg, int cls);
    option.per_instance = 1; option.name = "cg_host_pkt"; option.comment = "host packets: PID, speed, damage";
    cp_pid: coverpoint pid {
      bins out_t   = {4'b0001};  bins in_t    = {4'b1001};  bins sof_t   = {4'b0101};  bins setup_t = {4'b1101};
      bins data0   = {4'b0011};  bins data1   = {4'b1011};  bins data2   = {4'b0111};  bins mdata   = {4'b1111};
      bins ack     = {4'b0010};  bins nak     = {4'b1010};  bins stall   = {4'b1110};  bins nyet    = {4'b0110};
      bins ping    = {4'b0100};  bins split   = {4'b1000};  bins err_pre = {4'b1100};  bins reserved = {4'b0000};
    }
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    // 0 none, 1 CRC, 2 PID check, 3 length, 4 line, 5 align, 6 sync, 7 stuff, 8 aborted, 9 no SOP
    cp_dmg: coverpoint dmg {
      bins none = {0}; bins crc = {1}; bins pid_chk = {2}; bins length = {3};
      bins line_err = {4}; bins align_err = {5}; bins sync_err = {6}; bins stuff_err = {7};
      bins aborted = {8}; bins no_sop = {9};
    }
    // 0 token, 1 SOF, 2 PING, 3 DATA, 4 handshake, 5 other
    cp_cls: coverpoint cls { bins token = {0}; bins sof = {1}; bins ping = {2}; bins data = {3}; bins hs = {4}; bins other = {5}; }
    x_pid_sp: cross cp_pid, cp_sp;
    x_cls_dmg: cross cp_cls, cp_dmg {
      ignore_bins sof_len = binsof(cp_cls.sof) && binsof(cp_dmg.length);
    }
    x_dmg_sp: cross cp_dmg, cp_sp;
  endgroup

  // ------------------------------------------------------------------ cg_host_gap
  covergroup cg_host_gap with function sample(int sp, bit after_dut, int bucket);
    option.per_instance = 1; option.name = "cg_host_gap"; option.comment = "gap before a host packet";
    cp_sp:  coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_rel: coverpoint after_dut { bins host_after_host = {0}; bins host_after_dut = {1}; }
    // 0 below the minimum, 1 at the minimum, 2 low, 3 mid, 4 high, 5 at the maximum (host timeout limit), 6 beyond
    cp_gap: coverpoint bucket {
      bins below_min = {0}; bins at_min = {1}; bins low = {2}; bins mid = {3}; bins high = {4};
      bins at_max = {5}; bins beyond = {6};
    }
    x_gap: cross cp_sp, cp_rel, cp_gap;
  endgroup

  // ------------------------------------------------------------------ cg_host_ack
  covergroup cg_host_ack with function sample(int sp, int tt, int outcome);
    option.per_instance = 1; option.name = "cg_host_ack"; option.comment = "host ACK of IN data";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins bulk = {2}; bins intr = {3}; }
    // 0 on time, 1 at the accepted limit, 2 in the ambiguous zone, 3 late (must be ignored), 4 PHY error on the ACK,
    // 6 IN token again without ACK (retry)
    cp_out: coverpoint outcome {
      bins on_time = {0}; bins at_limit = {1}; bins ambiguous = {2}; bins late = {3};
      bins err = {4}; bins retry = {6};
    }
    x_ack: cross cp_sp, cp_tt, cp_out {
      ignore_bins ls_bulk = binsof(cp_sp.ls) && binsof(cp_tt.bulk);
    }
  endgroup

  // ------------------------------------------------------------------ cg_in_cond
  covergroup cg_in_cond with function sample(int sp, int tt, int cond, int rsp, int ep);
    option.per_instance = 1; option.name = "cg_in_cond"; option.comment = "IN token: endpoint condition vs DUT answer";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    // 0 halted, 1 data available, 2 ZLP requested, 3 nothing to send
    cp_cond: coverpoint cond { bins halted = {0}; bins has_data = {1}; bins zlp_req = {2}; bins nothing = {3}; }
    cp_rsp: coverpoint rsp {
      bins nak = {R_NAK}; bins stall = {R_STALL}; bins data0 = {R_DATA0}; bins data1 = {R_DATA1}; bins data2 = {R_DATA2};
    }
    cp_ep: coverpoint ep { bins ep0 = {0}; bins ep1 = {1}; bins epn = {2}; bins ep15 = {3}; }
    x_cond: cross cp_sp, cp_tt, cp_cond, cp_rsp {
      ignore_bins ls_no_bulk_iso = binsof(cp_sp.ls) && (binsof(cp_tt.bulk) || binsof(cp_tt.iso));
      ignore_bins data2_not_hs   = binsof(cp_rsp.data2) && !binsof(cp_sp.hs);
      ignore_bins data2_not_iso  = binsof(cp_rsp.data2) && !binsof(cp_tt.iso);
      ignore_bins iso_no_hshake  = binsof(cp_tt.iso) && (binsof(cp_rsp.nak) || binsof(cp_rsp.stall));
    }
    x_ep: cross cp_tt, cp_ep, cp_rsp {
      ignore_bins data2_not_iso  = binsof(cp_rsp.data2) && !binsof(cp_tt.iso);
      ignore_bins iso_no_hshake  = binsof(cp_tt.iso) && (binsof(cp_rsp.nak) || binsof(cp_rsp.stall));
    }
  endgroup

  // ------------------------------------------------------------------ cg_in_data
  covergroup cg_in_data with function sample(int sp, int tt, int rsp, int pl, bit underrun);
    option.per_instance = 1; option.name = "cg_in_data"; option.comment = "IN DATA packets: PID x payload size";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    cp_pid: coverpoint rsp { bins data0 = {R_DATA0}; bins data1 = {R_DATA1}; bins data2 = {R_DATA2}; }
    cp_pl: coverpoint pl {
      bins zlp = {0}; bins one = {1}; bins short_pkt = {2}; bins mps_m1 = {3}; bins mps = {4}; bins over = {5};
    }
    cp_under: coverpoint underrun { bins no = {0}; bins yes = {1}; }
    x_data: cross cp_sp, cp_tt, cp_pid, cp_pl {
      ignore_bins ls_no_bulk_iso = binsof(cp_sp.ls) && (binsof(cp_tt.bulk) || binsof(cp_tt.iso));
      ignore_bins data2_not_hs   = binsof(cp_pid.data2) && !binsof(cp_sp.hs);
      ignore_bins data2_not_iso  = binsof(cp_pid.data2) && !binsof(cp_tt.iso);
      ignore_bins over_is_error  = binsof(cp_pl.over);
    }
    x_under: cross cp_sp, cp_under {
      ignore_bins ok = binsof(cp_under.no);
    }
  endgroup

  // ------------------------------------------------------------------ cg_hs_iso
  covergroup cg_hs_iso with function sample(int tpf, int idx, int rsp);
    option.per_instance = 1; option.name = "cg_hs_iso"; option.comment = "HS isochronous IN: transactions per microframe";
    cp_tpf: coverpoint tpf { bins one = {0}; bins two = {1}; bins three = {2}; }
    cp_idx: coverpoint idx { bins first = {0}; bins second = {1}; bins third = {2}; }
    cp_pid: coverpoint rsp { bins data0 = {R_DATA0}; bins data1 = {R_DATA1}; bins data2 = {R_DATA2}; }
    x_hb: cross cp_tpf, cp_idx, cp_pid {
      ignore_bins idx_over_tpf = binsof(cp_tpf.one) && !binsof(cp_idx.first);
      ignore_bins idx3_two     = binsof(cp_tpf.two) && binsof(cp_idx.third);
    }
  endgroup

  // ------------------------------------------------------------------ cg_out_cond
  covergroup cg_out_cond with function sample(int k, int sp, int tt, int cond, int rsp, int ep);
    option.per_instance = 1; option.name = "cg_out_cond"; option.comment = "OUT / SETUP: endpoint condition vs DUT answer";
    cp_k:  coverpoint k  { bins out_tr = {PE_OUT}; bins setup_tr = {PE_SETUP}; }
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    // 0 halted, 1 no space, 2 space + NYET, 3 space
    cp_cond: coverpoint cond { bins halted = {0}; bins no_space = {1}; bins nyet_cond = {2}; bins space_ok = {3}; }
    cp_rsp: coverpoint rsp {
      bins none = {R_NONE}; bins ack = {R_ACK}; bins nak = {R_NAK}; bins stall = {R_STALL}; bins nyet = {R_NYET};
    }
    cp_ep: coverpoint ep { bins ep0 = {0}; bins ep1 = {1}; bins epn = {2}; bins ep15 = {3}; }
    x_cond: cross cp_k, cp_sp, cp_tt, cp_cond, cp_rsp {
      ignore_bins setup_only_ctrl = binsof(cp_k.setup_tr) && !binsof(cp_tt.ctrl);
      ignore_bins ls_no_bulk_iso  = binsof(cp_sp.ls) && (binsof(cp_tt.bulk) || binsof(cp_tt.iso));
      ignore_bins nyet_not_hs     = binsof(cp_rsp.nyet) && !binsof(cp_sp.hs);
      ignore_bins nyet_iso_int    = binsof(cp_rsp.nyet) && (binsof(cp_tt.iso) || binsof(cp_tt.intr));
      ignore_bins nyet_setup      = binsof(cp_rsp.nyet) && binsof(cp_k.setup_tr);
      ignore_bins iso_no_hshake   = binsof(cp_tt.iso) && !binsof(cp_rsp.none);
      ignore_bins hshake_needed   = !binsof(cp_tt.iso) && binsof(cp_rsp.none);
      ignore_bins setup_always_ack = binsof(cp_k.setup_tr) && (binsof(cp_cond.no_space) || binsof(cp_cond.nyet_cond));
    }
    x_ep: cross cp_k, cp_ep, cp_rsp {
      ignore_bins setup_ep0       = binsof(cp_k.setup_tr) && !binsof(cp_ep.ep0);
      ignore_bins nyet_setup      = binsof(cp_rsp.nyet) && binsof(cp_k.setup_tr);
    }
  endgroup

  // ------------------------------------------------------------------ cg_out_data
  covergroup cg_out_data with function sample(int sp, int tt, int dpid, int pl, bit dup, int rsp);
    option.per_instance = 1; option.name = "cg_out_data"; option.comment = "OUT DATA: PID x size, duplicates";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    cp_pid: coverpoint dpid { bins data0 = {4'b0011}; bins data1 = {4'b1011}; bins data2 = {4'b0111}; bins mdata = {4'b1111}; }
    cp_pl: coverpoint pl {
      bins zlp = {0}; bins one = {1}; bins short_pkt = {2}; bins mps_m1 = {3}; bins mps = {4}; bins over = {5};
    }
    cp_dup: coverpoint dup { bins fresh = {0}; bins duplicate = {1}; }
    cp_rsp: coverpoint rsp {
      bins none = {R_NONE}; bins ack = {R_ACK}; bins nak = {R_NAK}; bins stall = {R_STALL}; bins nyet = {R_NYET};
    }
    x_data: cross cp_sp, cp_tt, cp_pid, cp_pl {
      ignore_bins ls_no_bulk_iso = binsof(cp_sp.ls) && (binsof(cp_tt.bulk) || binsof(cp_tt.iso));
      ignore_bins hb_not_hs      = (binsof(cp_pid.data2) || binsof(cp_pid.mdata)) && !binsof(cp_sp.hs);
      ignore_bins hb_not_iso     = (binsof(cp_pid.data2) || binsof(cp_pid.mdata)) && !binsof(cp_tt.iso);
    }
    x_dup: cross cp_tt, cp_dup, cp_rsp {
      ignore_bins iso_no_dup  = binsof(cp_tt.iso) && binsof(cp_dup.duplicate);
      ignore_bins iso_hshake  = binsof(cp_tt.iso) && !binsof(cp_rsp.none);
      ignore_bins hshake_need = !binsof(cp_tt.iso) && binsof(cp_rsp.none);
      ignore_bins nyet_nonbulk = binsof(cp_rsp.nyet) && (binsof(cp_tt.intr) || binsof(cp_tt.iso));
    }
  endgroup

  // ------------------------------------------------------------------ cg_ping
  covergroup cg_ping with function sample(int tt, int cond, int rsp);
    option.per_instance = 1; option.name = "cg_ping"; option.comment = "HS PING";
    cp_tt: coverpoint tt { bins ctrl = {0}; bins bulk = {2}; bins intr = {3}; }
    // 0 halted, 1 no space, 2 space
    cp_cond: coverpoint cond { bins halted = {0}; bins no_space = {1}; bins space_ok = {2}; }
    cp_rsp: coverpoint rsp { bins ack = {R_ACK}; bins nak = {R_NAK}; bins stall = {R_STALL}; }
    x_ping: cross cp_tt, cp_cond, cp_rsp {
      ignore_bins intr_no_ping = binsof(cp_tt.intr);
    }
  endgroup

  // ------------------------------------------------------------------ cg_resp_time
  covergroup cg_resp_time with function sample(int k, int sp, bit is_data, int bucket);
    option.per_instance = 1; option.name = "cg_resp_time"; option.comment = "DUT turnaround time";
    cp_k:  coverpoint k  { bins in_tr = {PE_IN}; bins out_tr = {PE_OUT}; bins setup_tr = {PE_SETUP}; bins ping_tr = {PE_PING}; }
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_data: coverpoint is_data { bins handshake = {0}; bins data_pkt = {1}; }
    cp_t: coverpoint bucket {
      bins below_min = {0}; bins at_min = {1}; bins low = {2}; bins mid = {3}; bins high = {4};
      bins at_max = {5}; bins above_max = {6};
    }
    x_t: cross cp_k, cp_sp, cp_t {
      ignore_bins ping_not_hs = binsof(cp_k.ping_tr) && !binsof(cp_sp.hs);
    }
    x_kind: cross cp_data, cp_sp, cp_t;
  endgroup

  // ------------------------------------------------------------------ cg_toggle
  covergroup cg_toggle with function sample(int ev, int tt, int ep);
    option.per_instance = 1; option.name = "cg_toggle"; option.comment = "data toggle events";
    cp_ev: coverpoint ev {
      bins in_flip = {T_IN_FLIP}; bins out_flip = {T_OUT_FLIP}; bins setup_reset = {T_SETUP_RST};
      bins clear_halt = {T_CLR}; bins in_retry = {T_IN_RETRY}; bins out_dup = {T_OUT_DUP};
    }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    cp_ep: coverpoint ep { bins ep0 = {0}; bins ep1 = {1}; bins epn = {2}; bins ep15 = {3}; }
    x_ev: cross cp_ev, cp_tt {
      ignore_bins setup_ctrl  = binsof(cp_ev.setup_reset) && !binsof(cp_tt.ctrl);
      ignore_bins iso_toggle  = binsof(cp_tt.iso) && !binsof(cp_ev.clear_halt);
    }
    x_ep: cross cp_ev, cp_ep {
      ignore_bins setup_ep0   = binsof(cp_ev.setup_reset) && !binsof(cp_ep.ep0);
    }
  endgroup

  // ------------------------------------------------------------------ cg_ctrl_seq
  covergroup cg_ctrl_seq with function sample(int st);
    option.per_instance = 1; option.name = "cg_ctrl_seq"; option.comment = "control transfer stages on EP0";
    cp_st: coverpoint st {
      bins setup = {CS_SETUP}; bins in_data = {CS_IN_DATA}; bins in_zlp = {CS_IN_ZLP};
      bins out_data = {CS_OUT_DATA}; bins out_zlp = {CS_OUT_ZLP}; bins nak = {CS_NAK}; bins stall = {CS_STALL};
      // control read:   SETUP, IN data (one or more), OUT status
      bins read_xfer      = (CS_SETUP => CS_IN_DATA => CS_OUT_ZLP);
      bins read_multi     = (CS_SETUP => CS_IN_DATA => CS_IN_DATA => CS_OUT_ZLP);
      bins read_zlp_end   = (CS_IN_DATA => CS_IN_ZLP => CS_OUT_ZLP);
      // control write:  SETUP, OUT data (one or more), IN status
      bins write_xfer     = (CS_SETUP => CS_OUT_DATA => CS_IN_ZLP);
      bins write_multi    = (CS_SETUP => CS_OUT_DATA => CS_OUT_DATA => CS_IN_ZLP);
      // no-data control: SETUP, IN status
      bins nodata_xfer    = (CS_SETUP => CS_IN_ZLP);
      // aborts: a new SETUP in the middle of a transfer
      bins setup_after_in_data  = (CS_IN_DATA => CS_SETUP);
      bins setup_after_out_data = (CS_OUT_DATA => CS_SETUP);
      bins setup_after_setup    = (CS_SETUP => CS_SETUP);
      // flow control in the data stage and the status stage
      bins nak_in_data    = (CS_SETUP => CS_NAK => CS_IN_DATA);
      bins stall_data     = (CS_SETUP => CS_STALL);
      bins stall_status   = (CS_IN_DATA => CS_STALL);
      bins back_to_back   = (CS_OUT_ZLP => CS_SETUP);
    }
  endgroup

  // ------------------------------------------------------------------ cg_ignored
  covergroup cg_ignored with function sample(int why, int sp);
    option.per_instance = 1; option.name = "cg_ignored"; option.comment = "packets the DUT must ignore";
    cp_why: coverpoint why {
      bins wrong_addr      = {IG_ADDR};       bins disabled_ep     = {IG_DISABLED};
      bins ping_not_hs     = {IG_PING_NOT_HS}; bins bad_token       = {IG_BAD_TOKEN};
      bins data_no_token   = {IG_DATA_NO_TOKEN}; bins data_late     = {IG_DATA_LATE};
      bins data_other_dev  = {IG_DATA_OTHER};  bins data_corrupt    = {IG_DATA_BAD};
    }
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    x_why: cross cp_why, cp_sp {
      ignore_bins ping_hs      = binsof(cp_why.ping_not_hs) && binsof(cp_sp.hs);
    }
  endgroup

  // ------------------------------------------------------------------ cg_sof
  covergroup cg_sof with function sample(int sp, bit [10:0] frame, bit mid);
    option.per_instance = 1; option.name = "cg_sof"; option.comment = "SOF packets";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_frame: coverpoint frame {
      bins zero = {0}; bins low = {[1:7]}; bins mid_frame = {[8:2039]}; bins high = {[2040:2046]}; bins top = {2047};
    }
    cp_mid: coverpoint mid { bins between_transactions = {0}; bins after_token = {1}; }
    x_sof: cross cp_sp, cp_mid;
  endgroup

  // ------------------------------------------------------------------ cg_reset
  covergroup cg_reset with function sample(int st);
    option.per_instance = 1; option.name = "cg_reset"; option.comment = "reset in every protocol state";
    // 0 idle, 1 host packet in progress, 2 DUT packet in progress, 3 token waiting for its DATA, 4 IN data waiting for ACK
    cp_st: coverpoint st { bins idle = {0}; bins rx_busy = {1}; bins tx_busy = {2}; bins token_wait = {3}; bins ack_wait = {4}; }
  endgroup

  // ------------------------------------------------------------------ cg_tx_phy
  covergroup cg_tx_phy with function sample(int sp, int len, int stalls, bit underrun, bit aborted);
    option.per_instance = 1; option.name = "cg_tx_phy"; option.comment = "DUT packet shape and PHY back-pressure";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_len: coverpoint len {
      bins handshake = {1}; bins zlp = {3}; bins short_pkt = {[4:16]}; bins medium_pkt = {[17:64]}; bins long_pkt = {[65:1100]};
    }
    cp_stall: coverpoint stalls { bins none = {0}; bins few = {[1:4]}; bins many = {[5:16]}; bins lots = {[17:$]}; }
    cp_under: coverpoint underrun { bins no = {0}; bins yes = {1}; }
    cp_abort: coverpoint aborted { bins no = {0}; bins yes = {1}; }
    x_stall: cross cp_sp, cp_len, cp_stall;
  endgroup

  // ------------------------------------------------------------------ cg_token
  covergroup cg_token with function sample(int sp, int kind, int ep, bit hit, bit en, int tt);
    option.per_instance = 1; option.name = "cg_token"; option.comment = "token address and endpoint number";
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    cp_kind: coverpoint kind { bins in_tr = {PE_IN}; bins out_tr = {PE_OUT}; bins setup_tr = {PE_SETUP}; bins ping_tr = {PE_PING}; }
    cp_ep: coverpoint ep { bins ep[16] = {[0:15]}; }
    cp_hit: coverpoint hit { bins other_device = {0}; bins this_device = {1}; }
    cp_en: coverpoint en { bins disabled = {0}; bins enabled = {1}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    x_ep_kind: cross cp_kind, cp_ep iff (hit && en) {
      ignore_bins setup_only_ep0_ctrl = binsof(cp_kind.setup_tr) && !binsof(cp_ep) intersect {0};
    }
    x_match: cross cp_kind, cp_hit, cp_en {
      ignore_bins other_dev_en = binsof(cp_hit.other_device) && binsof(cp_en.disabled);
    }
    x_sp_kind: cross cp_sp, cp_kind {
      ignore_bins ping_not_hs = binsof(cp_kind.ping_tr) && !binsof(cp_sp.hs);
    }
    x_tt_kind: cross cp_tt, cp_kind iff (hit && en) {
      ignore_bins setup_only_ctrl = binsof(cp_kind.setup_tr) && !binsof(cp_tt.ctrl);
      ignore_bins ping_not_intr   = binsof(cp_kind.ping_tr) && (binsof(cp_tt.intr) || binsof(cp_tt.iso));
    }
  endgroup

  // ------------------------------------------------------------------ cg_xfer_type
  // One view per transfer type: which transactions, at which speed, ended how.
  covergroup cg_xfer_type with function sample(int tt, int kind, int sp, int outcome);
    option.per_instance = 1; option.name = "cg_xfer_type"; option.comment = "transfer type x transaction x speed x outcome";
    cp_tt: coverpoint tt { bins ctrl = {0}; bins iso = {1}; bins bulk = {2}; bins intr = {3}; }
    cp_kind: coverpoint kind { bins in_tr = {PE_IN}; bins out_tr = {PE_OUT}; bins setup_tr = {PE_SETUP}; bins ping_tr = {PE_PING}; }
    cp_sp: coverpoint sp { bins ls = {0}; bins fs = {1}; bins hs = {2}; }
    // 0 ACK, 1 NAK, 2 STALL, 3 NYET, 4 DATA full-size, 5 DATA short, 6 DATA zero length, 7 no handshake (isochronous OUT)
    cp_out: coverpoint outcome {
      bins ack = {0}; bins nak = {1}; bins stall = {2}; bins nyet = {3};
      bins data_full = {4}; bins data_short = {5}; bins data_zlp = {6}; bins consumed = {7};
    }
    x_xfer: cross cp_tt, cp_kind, cp_sp, cp_out {
      // direction / answer legality
      ignore_bins in_answers       = binsof(cp_kind.in_tr)    && (binsof(cp_out.ack) || binsof(cp_out.nyet) || binsof(cp_out.consumed));
      ignore_bins out_answers      = binsof(cp_kind.out_tr)   && (binsof(cp_out.data_full) || binsof(cp_out.data_short) || binsof(cp_out.data_zlp));
      ignore_bins setup_answers    = binsof(cp_kind.setup_tr) && !binsof(cp_out.ack);
      ignore_bins ping_answers     = binsof(cp_kind.ping_tr)  && (binsof(cp_out.nyet) || binsof(cp_out.data_full) || binsof(cp_out.data_short) || binsof(cp_out.data_zlp) || binsof(cp_out.consumed));
      // transaction / transfer type legality
      ignore_bins setup_not_ctrl   = binsof(cp_kind.setup_tr) && !binsof(cp_tt.ctrl);
      ignore_bins ping_not_ctl_blk = binsof(cp_kind.ping_tr)  && (binsof(cp_tt.intr) || binsof(cp_tt.iso));
      ignore_bins ping_not_hs      = binsof(cp_kind.ping_tr)  && !binsof(cp_sp.hs);
      ignore_bins nyet_rules       = binsof(cp_out.nyet) && (!binsof(cp_sp.hs) || binsof(cp_tt.intr) || binsof(cp_tt.iso) || binsof(cp_kind.setup_tr));
      ignore_bins iso_no_hshake    = binsof(cp_tt.iso) && (binsof(cp_out.ack) || binsof(cp_out.nak) || binsof(cp_out.stall) || binsof(cp_out.nyet));
      ignore_bins consumed_iso     = !binsof(cp_tt.iso) && binsof(cp_out.consumed);
      ignore_bins iso_out_only     = binsof(cp_tt.iso) && binsof(cp_kind.setup_tr);
      ignore_bins ls_types         = binsof(cp_sp.ls) && (binsof(cp_tt.bulk) || binsof(cp_tt.iso));
    }
  endgroup

  // ------------------------------------------------------------------ cg_pid_seq
  covergroup cg_pid_seq with function sample(int dir, int tt, int ev);
    option.per_instance = 1; option.name = "cg_pid_seq"; option.comment = "data PID sequence on one endpoint";
    cp_dir: coverpoint dir { bins in_dir = {0}; bins out_dir = {1}; }
    cp_tt: coverpoint tt { bins ctrl = {0}; bins bulk = {2}; bins intr = {3}; }
    // 0 first packet, 1 DATA0 -> DATA1, 2 DATA1 -> DATA0, 3 DATA0 repeated, 4 DATA1 repeated
    cp_ev: coverpoint ev { bins first = {0}; bins d0_to_d1 = {1}; bins d1_to_d0 = {2}; bins d0_repeat = {3}; bins d1_repeat = {4}; }
    x_seq: cross cp_dir, cp_tt, cp_ev {
      ignore_bins first_always = binsof(cp_ev.first);
    }
  endgroup

  // ------------------------------------------------------------------ cg_txn_seq
  covergroup cg_txn_seq with function sample(int prev, int cur);
    option.per_instance = 1; option.name = "cg_txn_seq"; option.comment = "previous / current transaction on the bus";
    // 0 IN, 1 OUT, 2 SETUP, 3 PING, 4 SOF
    cp_prev: coverpoint prev { bins in_tr = {0}; bins out_tr = {1}; bins setup_tr = {2}; bins ping_tr = {3}; bins sof_tr = {4}; }
    cp_cur:  coverpoint cur  { bins in_tr = {0}; bins out_tr = {1}; bins setup_tr = {2}; bins ping_tr = {3}; bins sof_tr = {4}; }
    x_seq: cross cp_prev, cp_cur;
  endgroup

  // ------------------------------------------------------------------ state kept between calls
  sb_cs_e  prev_cs;
  bit      cov_on = 1;
  int      last_pid [2][16];            // last DATA PID per direction (0 IN, 1 OUT) and endpoint: -1 none, 0 DATA0, 1 DATA1
  int      prev_kind = -1;              // 0 IN, 1 OUT, 2 SETUP, 3 PING, 4 SOF

  function new();
    cg_host_pkt = new();  cg_host_gap = new();  cg_host_ack = new();
    cg_in_cond  = new();  cg_in_data  = new();  cg_hs_iso   = new();
    cg_out_cond = new();  cg_out_data = new();  cg_ping     = new();
    cg_resp_time = new(); cg_toggle   = new();  cg_ctrl_seq = new();
    cg_ignored  = new();  cg_sof      = new();  cg_reset    = new();
    cg_tx_phy   = new();
    cg_token    = new();  cg_xfer_type = new(); cg_pid_seq = new(); cg_txn_seq = new();
    prev_cs = CS_NONE;
    foreach (last_pid[d, e]) last_pid[d][e] = -1;
  endfunction

  // ------------------------------------------------------------------ hooks called by the core
  virtual function void host_pkt(sb_pkt p, bit good);
    int dmg, cls;
    if (!cov_on) return;
    dmg = 0;
    if (p.nosop)                         dmg = 9;
    else if (p.aborted)                  dmg = 8;
    else if (p.errs[0])                  dmg = 4;
    else if (p.errs[1])                  dmg = 5;
    else if (p.errs[2])                  dmg = 6;
    else if (p.errs[3])                  dmg = 7;
    else if (!p.pid_ok)                  dmg = 2;
    else if (!p.shape_ok)                dmg = 3;
    else if (!p.crc_ok)                  dmg = 1;
    case (p.cls)
      SB_C_TOKEN: cls = 0;
      SB_C_SOF:   cls = 1;
      SB_C_PING:  cls = 2;
      SB_C_DATA:  cls = 3;
      SB_C_HS:    cls = 4;
      default:    cls = 5;
    endcase
    if (p.b.size() == 0) return;
    cg_host_pkt.sample(p.b[0][3:0], spi(p.speed), dmg, cls);
  endfunction

  virtual function void host_gap(bit [1:0] speed, longint unsigned gap, bit after_dut, int unsigned mn, int unsigned mx);
    if (!cov_on) return;
    cg_host_gap.sample(spi(speed), after_dut, win_bucket(gap, mn, mx));
  endfunction

  virtual function void host_ack(bit [1:0] speed, bit [1:0] tt, longint unsigned gap, int unsigned ok, int unsigned stray,
                                 bit is_ack, bit err_tail, bit clean_pkt);
    int o;
    if (!cov_on) return;
    if (!clean_pkt || err_tail)          o = 4;
    else if (gap >= stray)               o = 3;
    else if (gap > ok)                   o = 2;
    else if (gap + 2 >= ok)              o = 1;
    else                                 o = 0;
    cg_host_ack.sample(spi(speed), tt, o);
  endfunction

  virtual function void in_retry(bit [1:0] speed, bit [1:0] tt, bit [3:0] ep);
    if (!cov_on) return;
    cg_host_ack.sample(spi(speed), tt, 6);
    cg_toggle.sample(T_IN_RETRY, tt, ep_class(ep));
  endfunction

  virtual function void txn(sb_exp e, sb_pkt t, sb_allow x, longint unsigned delay, int unsigned tmin, int unsigned tmax,
                            int unsigned maxp, bit tog_out_exp, int unsigned mf_idx);
    int sp, tt, rsp, cond, pl, bkt;
    bit is_data, dup;
    sb_cs_e cs;
    if (!cov_on) return;
    sp = spi(e.speed); tt = e.a.tt;
    // ---- what the DUT sent
    rsp = R_NONE;
    if (t.cls == SB_C_HS) begin
      case (t.pid)
        SB_PID_ACK:   rsp = R_ACK;
        SB_PID_NAK:   rsp = R_NAK;
        SB_PID_STALL: rsp = R_STALL;
        SB_PID_NYET:  rsp = R_NYET;
        default:      rsp = R_NONE;
      endcase
    end
    else if (t.cls == SB_C_DATA) begin
      case (t.pid)
        SB_PID_DATA0: rsp = R_DATA0;
        SB_PID_DATA1: rsp = R_DATA1;
        SB_PID_DATA2: rsp = R_DATA2;
        default:      rsp = R_MDATA;
      endcase
    end
    is_data = (t.cls == SB_C_DATA);
    bkt = win_bucket(delay, tmin, tmax);
    sample_xfer(e, t, rsp, tt, sp, maxp);
    cg_resp_time.sample(e.kind, sp, is_data, bkt);

    case (e.kind)
      PE_IN: begin
        cond = e.a.stalled ? 0 : (e.a.avail ? 1 : (e.a.zlp ? 2 : 3));
        if (rsp == R_NAK || rsp == R_STALL || rsp == R_DATA0 || rsp == R_DATA1 || rsp == R_DATA2)
          cg_in_cond.sample(sp, tt, cond, rsp, ep_class(e.ep));
        if (is_data) begin
          pl = pl_class(t.pay.size(), maxp);
          cg_in_data.sample(sp, tt, rsp, pl, e.a.underrun);
          if (sp == 2 && tt == 1) cg_hs_iso.sample(e.a.tpf, mf_idx, rsp);
        end
        if (e.ep == 0 && tt == 0) begin
          cs = !is_data ? ((rsp == R_STALL) ? CS_STALL : CS_NAK) : ((t.pay.size() == 0) ? CS_IN_ZLP : CS_IN_DATA);
          cg_ctrl_seq.sample(cs);
        end
      end
      PE_OUT, PE_SETUP: begin
        cond = e.a.stalled ? 0 : (!e.a.space ? 1 : (e.a.nyet ? 2 : 3));
        pl = pl_class(e.pay.size(), maxp);
        dup = 0;
        if (e.kind == PE_OUT && (e.dpid == SB_PID_DATA0 || e.dpid == SB_PID_DATA1))
          dup = ((e.dpid == SB_PID_DATA1) != tog_out_exp);
        cg_out_cond.sample(e.kind, sp, tt, cond, rsp, ep_class(e.ep));
        cg_out_data.sample(sp, tt, e.dpid, pl, dup, rsp);
        if (e.kind == PE_OUT && dup && (rsp == R_ACK || rsp == R_NYET)) cg_toggle.sample(T_OUT_DUP, tt, ep_class(e.ep));
        if (e.ep == 0 && tt == 0) begin
          if (e.kind == PE_SETUP)                    cs = (rsp == R_ACK) ? CS_SETUP : ((rsp == R_STALL) ? CS_STALL : CS_NAK);
          else if (rsp == R_NAK)                     cs = CS_NAK;
          else if (rsp == R_STALL)                   cs = CS_STALL;
          else                                       cs = (e.pay.size() == 0) ? CS_OUT_ZLP : CS_OUT_DATA;
          cg_ctrl_seq.sample(cs);
        end
      end
      PE_PING: begin
        cond = e.a.stalled ? 0 : (!e.a.space ? 1 : 2);
        if (rsp == R_ACK || rsp == R_NAK || rsp == R_STALL) cg_ping.sample(tt, cond, rsp);
      end
      default: ;
    endcase
  endfunction

  // transfer type x transaction x speed x outcome, and the DATA PID sequence per endpoint
  protected function void sample_xfer(sb_exp e, sb_pkt t, int rsp, int tt, int sp, int unsigned maxp);
    int o = -1, d, ev;
    int pid = -1;
    case (e.kind)
      PE_IN: begin
        if (rsp == R_NAK) o = 1; else if (rsp == R_STALL) o = 2;
        else if (rsp == R_DATA0 || rsp == R_DATA1 || rsp == R_DATA2 || rsp == R_MDATA) begin
          o = (t.pay.size() == 0) ? 6 : ((t.pay.size() >= maxp) ? 4 : 5);
          if (rsp == R_DATA0) pid = 0; else if (rsp == R_DATA1) pid = 1;
        end
      end
      PE_OUT, PE_SETUP, PE_PING: begin
        if (rsp == R_ACK) o = 0; else if (rsp == R_NAK) o = 1; else if (rsp == R_STALL) o = 2; else if (rsp == R_NYET) o = 3;
        if (e.kind == PE_OUT && (rsp == R_ACK || rsp == R_NYET)) begin
          if (e.dpid == SB_PID_DATA0) pid = 0; else if (e.dpid == SB_PID_DATA1) pid = 1;
        end
        if (e.kind == PE_SETUP && rsp == R_ACK) begin last_pid[0][e.ep] = -1; last_pid[1][e.ep] = -1; end
      end
      default: ;
    endcase
    if (o >= 0) cg_xfer_type.sample(tt, e.kind, sp, o);
    if (pid >= 0) begin
      d = (e.kind == PE_IN) ? 0 : 1;
      if      (last_pid[d][e.ep] < 0)      ev = 0;
      else if (last_pid[d][e.ep] == pid)   ev = pid ? 4 : 3;
      else                                 ev = pid ? 1 : 2;
      last_pid[d][e.ep] = pid;
      cg_pid_seq.sample(d, tt, ev);
    end
  endfunction

  virtual function void token(sb_pkt p, bit addr_hit, bit ep_en);
    int k;
    if (!cov_on) return;
    case (p.pid)
      SB_PID_IN:    k = PE_IN;
      SB_PID_OUT:   k = PE_OUT;
      SB_PID_SETUP: k = PE_SETUP;
      SB_PID_PING:  k = PE_PING;
      default:      return;
    endcase
    cg_token.sample(spi(p.speed), k, p.ep, addr_hit, ep_en, p.snap.tt);
    if (addr_hit && ep_en) begin
      if (prev_kind >= 0) cg_txn_seq.sample(prev_kind, kind_idx(k));
      prev_kind = kind_idx(k);
    end
  endfunction

  protected function int kind_idx(int k);
    case (k) PE_IN: return 0; PE_OUT: return 1; PE_SETUP: return 2; default: return 3; endcase
  endfunction

  virtual function void iso_out(sb_exp e, int unsigned maxp);
    if (!cov_on) return;
    cg_xfer_type.sample(e.a.tt, PE_OUT, spi(e.speed), 7);
    cg_out_cond.sample(PE_OUT, spi(e.speed), e.a.tt, e.a.stalled ? 0 : (!e.a.space ? 1 : (e.a.nyet ? 2 : 3)),
                       R_NONE, ep_class(e.ep));
    cg_out_data.sample(spi(e.speed), e.a.tt, e.dpid, pl_class(e.pay.size(), maxp), 0, R_NONE);
  endfunction

  virtual function void ignored(int why, bit [1:0] speed);
    if (!cov_on) return;
    cg_ignored.sample(why, spi(speed));
  endfunction

  virtual function void sof(sb_pkt p, bit mid);
    if (!cov_on) return;
    cg_sof.sample(spi(p.speed), p.frame, mid);
    if (prev_kind >= 0) cg_txn_seq.sample(prev_kind, 4);
    prev_kind = 4;
  endfunction

  virtual function void reset_ev(bit rx_busy, bit tx_busy, bit pend_tok, bit ack_wait);
    int st;
    if (!cov_on) return;
    st = tx_busy ? 2 : (rx_busy ? 1 : (ack_wait ? 4 : (pend_tok ? 3 : 0)));
    cg_reset.sample(st);
    prev_kind = -1;
    cg_ctrl_seq.sample(CS_NONE);
  endfunction

  virtual function void toggle_ev(int ev, bit [1:0] tt, bit [3:0] ep);
    if (!cov_on) return;
    if (ev == T_CLR) begin last_pid[0][ep] = -1; last_pid[1][ep] = -1; end
    cg_toggle.sample(ev, tt, ep_class(ep));
  endfunction

  virtual function void tx_pkt(bit [1:0] speed, int unsigned len, int unsigned stalls, bit underrun, bit aborted);
    if (!cov_on) return;
    cg_tx_phy.sample(spi(speed), len, stalls, underrun, aborted);
  endfunction

  // ------------------------------------------------------------------ report
  virtual function string rep();
    string s;
    real   tot = 0.0;
    int    n = 0;
    s = "\n  functional coverage (percent of the non-ignored bins)\n  ------------------------------------------\n";
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_host_pkt",  cg_host_pkt.get_inst_coverage())};   tot += cg_host_pkt.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_host_gap",  cg_host_gap.get_inst_coverage())};   tot += cg_host_gap.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_host_ack",  cg_host_ack.get_inst_coverage())};   tot += cg_host_ack.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_in_cond",   cg_in_cond.get_inst_coverage())};    tot += cg_in_cond.get_inst_coverage();   n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_in_data",   cg_in_data.get_inst_coverage())};    tot += cg_in_data.get_inst_coverage();   n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_hs_iso",    cg_hs_iso.get_inst_coverage())};     tot += cg_hs_iso.get_inst_coverage();    n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_out_cond",  cg_out_cond.get_inst_coverage())};   tot += cg_out_cond.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_out_data",  cg_out_data.get_inst_coverage())};   tot += cg_out_data.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_ping",      cg_ping.get_inst_coverage())};       tot += cg_ping.get_inst_coverage();      n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_resp_time", cg_resp_time.get_inst_coverage())};  tot += cg_resp_time.get_inst_coverage(); n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_toggle",    cg_toggle.get_inst_coverage())};     tot += cg_toggle.get_inst_coverage();    n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_ctrl_seq",  cg_ctrl_seq.get_inst_coverage())};   tot += cg_ctrl_seq.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_ignored",   cg_ignored.get_inst_coverage())};    tot += cg_ignored.get_inst_coverage();   n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_sof",       cg_sof.get_inst_coverage())};        tot += cg_sof.get_inst_coverage();       n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_reset",     cg_reset.get_inst_coverage())};      tot += cg_reset.get_inst_coverage();     n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_tx_phy",    cg_tx_phy.get_inst_coverage())};     tot += cg_tx_phy.get_inst_coverage();    n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_token", cg_token.get_inst_coverage())};  tot += cg_token.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_xfer_type", cg_xfer_type.get_inst_coverage())};  tot += cg_xfer_type.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_pid_seq", cg_pid_seq.get_inst_coverage())};  tot += cg_pid_seq.get_inst_coverage();  n++;
    s = {s, $sformatf("  %-16s %6.1f\n", "cg_txn_seq", cg_txn_seq.get_inst_coverage())};  tot += cg_txn_seq.get_inst_coverage();  n++;
    s = {s, $sformatf("  ------------------------------------------\n  %-16s %6.1f\n", "average", tot / n)};
    return s;
  endfunction

endclass
