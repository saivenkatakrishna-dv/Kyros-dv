#!/bin/bash
# Usage: TEST=<test> UVM_VERBOSITY=UVM_LOW SEED=1 scripts/run_vcs.sh [extra simv args]
set -e
cd "$(dirname "$0")/.."
vcs -full64 -sverilog -ntb_opts uvm-1.2 -timescale=1ns/1ps  -f filelist/usb_pl.f -top usb_pl_top -o simv -l compile.log
./simv +UVM_TESTNAME=${TEST:-usb_pl_test}  +UVM_VERBOSITY=${UVM_VERBOSITY:-UVM_MEDIUM}  +ntb_random_seed=${SEED:-1} -l sim.log "$@"
