import subprocess, sys, os, re, concurrent.futures as cf
# bug id : (description, set of acceptable rule IDs, extra plusargs)
M = {
 1:("IN data with wrong DATA PID",{"SB_DATA_PID"}),
 2:("IN retry (no ACK) uses the other PID",{"SB_DATA_PID","SB_RETRY"}),
 3:("IN data CRC16 wrong",{"SB_DATA_CRC16"}),
 4:("IN payload byte corrupted",{"SB_DATA_PAYLOAD"}),
 5:("IN payload one byte too long",{"SB_DATA_PAYLOAD","SB_DATA_ZLP"}),
 6:("NAK although data available",{"SB_RESP_KIND"}),
 7:("ACK for OUT data with bad CRC16",{"SB_RESP_UNEXPECTED"}),
 8:("no ACK for SETUP",{"SB_RESP_MISSING"}),
 9:("response too early",{"SB_RESP_EARLY"}),
 10:("response too late",{"SB_RESP_LATE"}),
 11:("answers IN for another address",{"SB_RESP_UNEXPECTED"}),
 12:("answers SOF",{"SB_RESP_UNEXPECTED"}),
 13:("NAK for SETUP",{"SB_RESP_KIND"}),
 14:("NAK on toggle mismatch (must ACK)",{"SB_RESP_KIND"}),
 15:("NAK instead of STALL on IN",{"SB_RESP_KIND"}),
 16:("NYET below high speed",{"SB_HS_ONLY","SB_RESP_KIND"}),
 17:("handshake PID check field wrong",{"SB_TX_PID"}),
 18:("handshake is two bytes",{"SB_TX_SHAPE","SB_TX_HS_FRAME"}),
 19:("first DATA byte without tx_byte_sop",{"SB_TX_SOP"}),
 20:("tx_byte_valid drops inside packet",{"SB_TX_GAP"}),
 21:("tx_byte changes while tx_byte_ready low",{"SB_TX_STABLE"}),
 23:("setup_data byte corrupted",{"SB_SETUP_DELIV"}),
 24:("setup_data never delivered",{"SB_SETUP_DELIV"}),
 25:("in_transaction_ack_valid missing",{"SB_ACKV"}),
 26:("underrun not signalled",{"SB_UNDERRUN"}),
 27:("ZLP although data available",{"SB_DATA_ZLP","SB_DATA_PAYLOAD"}),
 28:("IN data larger than max packet size",{"SB_DATA_LEN"}),
 29:("ACK for oversize OUT packet",{"SB_RESP_KIND"}),
 30:("DATA0 after SETUP (must be DATA1)",{"SB_DATA_PID"}),
 31:("DATA2 at LS/FS",{"SB_HS_ONLY","SB_DATA_PID"}),
 32:("PING answered with wrong handshake",{"SB_RESP_KIND"}),
 33:("OUT payload delivered twice",{"SB_OUT_DELIV"}),
 34:("answers token with bad CRC5",{"SB_RESP_UNEXPECTED"}),
 35:("ACKs data that had a PHY error",{"SB_RESP_UNEXPECTED"}),
 36:("answers packet with bad PID check",{"SB_RESP_UNEXPECTED"}),
 37:("NAK on isochronous IN",{"SB_RESP_KIND"}),
 38:("ACK on isochronous OUT",{"SB_RESP_UNEXPECTED"}),
 39:("endpoint_toggle_clr ignored",{"SB_DATA_PID"}),
 40:("toggle not advanced after host ACK",{"SB_DATA_PID"}),
 41:("X on tx_byte_sop",{"SB_X_TX"}),
 42:("in_transaction_ack_valid with wrong endpoint",{"SB_ACKV"}),
 43:("payload_request without IN token",{"SB_EP_REQ"}),
 44:("setup_data only 7 bytes",{"SB_SETUP_FRAME","SB_SETUP_DELIV"}),
 45:("response while host data packet still active",{"SB_TX_COLLISION"}),
 47:("PING answered below high speed",{"SB_RESP_UNEXPECTED"}),
 48:("send_zlp ignored, data sent",{"SB_DATA_ZLP"}),
 49:("HS isochronous wrong DATA PID",{"SB_DATA_PID"}),
 50:("force_bitstuff_err without underrun",{"SB_FBE_SPURIOUS"}),
 51:("STALL for SETUP",{"SB_RESP_KIND"}),
 52:("ACK for OUT on halted endpoint",{"SB_RESP_KIND"}),
 54:("mismatched (duplicate) OUT data delivered",{"SB_OUT_DELIV"}),
 55:("setup_data delivered twice",{"SB_SETUP_DELIV"}),
 57:("tx_byte_valid high during reset",{"SB_RST_TX"}),
 58:("IN data sent without payload stream",{"SB_DATA_PAYLOAD"}),
 59:("wrong endpoint_address at payload_request",{"SB_EP_ADDR"}),
 61:("NYET on interrupt OUT",{"SB_RESP_KIND"}),
 62:("retry data differs from first transmission",{"SB_RETRY","SB_DATA_PAYLOAD"}),
}
def run(b, extra=()):
    extra = list(extra) + os.environ.get("MUT_ARGS", "").split()      # e.g. MUT_ARGS="+PACE=1"
    r = subprocess.run(["./obj_dir/Vsb_tb", f"+BUG={b}", *extra], capture_output=True, text=True, timeout=600)
    fails = {}
    for l in r.stdout.splitlines():
        m = re.match(r"FAILRULE (\S+) (\d+)", l)
        if m: fails[m.group(1)] = int(m.group(2))
    m = re.search(r"RESULT bug=\d+ errors=(\d+) warnings=(\d+)", r.stdout)
    return b, fails, (int(m.group(1)) if m else -1), (int(m.group(2)) if m else -1)
if __name__ == "__main__":
    sel = [int(x) for x in sys.argv[1:]] or sorted(M)
    ok = 0; bad = []
    with cf.ThreadPoolExecutor(2) as ex:
        for b, fails, e, w in ex.map(run, sel):
            desc, exp = M[b]
            hit = exp & set(fails)
            status = "CAUGHT " if hit else "MISSED "
            if hit: ok += 1
            else: bad.append(b)
            print(f"{status} bug {b:2d}  {desc:48s} expected {sorted(exp)}  got {dict(sorted(fails.items()))}")
    print(f"\n{ok}/{len(sel)} injected bugs caught", "" if not bad else f"  MISSED: {bad}")
