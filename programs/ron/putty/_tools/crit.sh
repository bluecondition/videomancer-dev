#!/bin/bash
# crit.sh <name> [config] [seed]: routes one config like the stock flow and shows its slowest path, hop by hop (scratch under .putty_work/skew, deleted afterwards)
R=/home/ron/videomancer-dev; p=$1; c=${2:-hd_analog}; s=${3:-1}
K=$R/.putty_work/skew/crit_$p.$c; mkdir -p $K
source $R/videomancer-sdk/build/oss-cad-suite/environment >/dev/null 2>&1
J=$K/bitstreams/$c.json
[ -f $K/keep.json ] && J=$K/keep.json || make -C $R/videomancer-sdk/fpga PROGRAM=$p PROJECT_ROOT=$R/programs/ron/putty/$p/ CONFIG=$c BUILD_ROOT=$K $J > $K/synth.log 2>&1
timeout -k 5 420 nextpnr-ice40 --hx4k --package tq144 --pcf $R/videomancer-sdk/fpga/hardware/rev_b/constraints/pin_map.pcf --freq 74.25 --json $J --asc $K/x$s.asc --seed $s --timing-allow-fail -l $K/route$s.log >/dev/null 2>&1
grep -a "Max frequency for clock" $K/route$s.log | tail -1
python3 - $K/route$s.log <<'PY'
import re, sys
t = open(sys.argv[1], errors="replace").read()
i = t.rfind("Critical path report for clock")
t = t[i:]
j = t.find("Critical path report", 30)
t = t[:j if j > 0 else None]
log = rt = 0
for l in t.splitlines():
    m = re.search(r"(Source|Sink|Setup|logic|clk-to-q|routing|setup)?.*?([\d.]+)\s+([\d.]+)\s+(Source|Net|Setup)?\s*(\S+)", l)
    if "Source" in l or "Setup" in l or " Net " in l or re.search(r"Sink", l):
        print(re.sub(r"u_core_top\.program_top_inst\.|_SB_\w+|\$SB\w+", "", l.replace("Info:", ""))[:150])
PY
rm -f $K/x$s.asc
