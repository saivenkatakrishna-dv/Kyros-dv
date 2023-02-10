# Scoreboard self-test (no DUT, no UVM needed)

`sb_tb.sv` contains a cycle-accurate host model and a *reference USB device written from the spec*.
It drives `env/usb_pl_sb_core.sv` through LS / FS / HS and control, bulk, interrupt and isochronous
traffic, including bad CRCs, wrong addresses, retries, toggles, NYET / PING, high-speed underrun and reset.
`+BUG=n` switches on one deliberate device bug; the checker must report the matching rule.

    verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTH -I../../env --top sb_tb sb_tb.sv
    ./obj_dir/Vsb_tb +BUG=0            # clean device: must print "errors=0 warnings=0"
    python3 run_mut.py                 # all injected bugs (56), prints CAUGHT / MISSED

Device timing in the model is for the 60 MHz clock (LS 80..260, FS 10..32, HS 1..24).  The two others are not checker defects: bug 41 is "X on tx_byte_sop"
(Verilator is 2-state, run the same idea in xrun to exercise SB_X_TX / SB_X_EP) and bug 45
(collision) was mistimed - SB_TX_COLLISION was confirmed with a directed test instead.
The device model and the checker were written by the same author, so this proves the checker is
self-consistent and sensitive; it does not replace checking the rules against the specification.

Result at 60 MHz before `force_bitstuff_err` was removed: clean device 0 errors / 0 warnings (also with random PHY ready); 56 of 57
injected bugs caught.  The one miss, bug 41 (X on `tx_byte_sop`), cannot be tested in Verilator (2-state); run it in xrun.
After the removal (bug 50 deleted, underrun only at HS) the self-test has not been re-run yet.

Added with the spec-timed stimulus: `+PACE=1` runs the host and the PHY ready at the real byte rate (LS 320, FS 40, HS 1 clocks
per byte), `+SHORTGAP=1` makes the host leave only 2 clocks between its packets (must be reported as `SB_STIM_GAP`).
`MUT_ARGS="+PACE=1" python3 run_mut.py [bug ids]` runs the injected-bug sweep with extra arguments. The host gaps of the
model are spec-legal (LS 160, FS 20, HS 14 clocks between its packets).

`+STALL=<n>` (with `+PACE=1`): up to n extra random clocks of `tx_byte_ready` low after each accepted byte. Clean-device runs with STALL 40 and 320 give 0 errors.
