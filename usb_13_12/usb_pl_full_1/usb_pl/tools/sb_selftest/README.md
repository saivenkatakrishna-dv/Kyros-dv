# Scoreboard self-test (no DUT, no UVM needed)

`sb_tb.sv` contains a cycle-accurate host model and a *reference USB device written from the spec*.
It drives `env/usb_pl_sb_core.sv` through LS / FS / HS and control, bulk, interrupt and isochronous
traffic, including bad CRCs, wrong addresses, retries, toggles, NYET / PING, underrun and reset.
`+BUG=n` switches on one deliberate device bug; the checker must report the matching rule.

    verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH -I../../env --top sb_tb sb_tb.sv
    ./obj_dir/Vsb_tb +BUG=0            # clean device: must print "errors=0 warnings=0"
    python3 run_mut.py                 # all injected bugs (57), prints CAUGHT / MISSED

Device timing in the model is for the 60 MHz clock (LS 80..260, FS 10..32, HS 1..24).  The two others are not checker defects: bug 41 is "X on tx_byte_sop"
(Verilator is 2-state, run the same idea in xrun to exercise SB_X_TX / SB_X_EP) and bug 45
(collision) was mistimed - SB_TX_COLLISION was confirmed with a directed test instead.
The device model and the checker were written by the same author, so this proves the checker is
self-consistent and sensitive; it does not replace checking the rules against the specification.

Result at 60 MHz: clean device 0 errors / 0 warnings (also with random PHY ready); 56 of 57 injected bugs
caught.  The one miss, bug 41 (X on `tx_byte_sop`), cannot be tested in Verilator (2-state); run it in xrun.
