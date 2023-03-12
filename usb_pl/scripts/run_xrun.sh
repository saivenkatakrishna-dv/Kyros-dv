#!/bin/bash
# Usage: TEST=<test> UVM_VERBOSITY=UVM_LOW SEED=1 scripts/run_xrun.sh [extra xrun args]
set -e
cd "$(dirname "$0")/.."
xrun -uvm -sv -f filelist/usb_pl.f -top usb_pl_top  +UVM_TESTNAME=${TEST:-usb_pl_test}  +UVM_VERBOSITY=${UVM_VERBOSITY:-UVM_MEDIUM}  -svseed ${SEED:-random} -access +rwc "$@"
