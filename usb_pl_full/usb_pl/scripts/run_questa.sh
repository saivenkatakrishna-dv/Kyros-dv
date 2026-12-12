#!/bin/bash
# Usage: TEST=<test> UVM_VERBOSITY=UVM_LOW SEED=1 scripts/run_questa.sh [extra vsim args]
set -e
cd "$(dirname "$0")/.."
vlog -sv -f filelist/usb_pl.f
vsim -c -sv_seed ${SEED:-random} work.usb_pl_top  +UVM_TESTNAME=${TEST:-usb_pl_test}  +UVM_VERBOSITY=${UVM_VERBOSITY:-UVM_MEDIUM}  -do "run -all; quit -f" "$@"
