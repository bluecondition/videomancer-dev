#!/bin/bash
# hs.sh <name> [seed]: one HD HDMI route of programs/ron/putty/<name> at the builder's seed (router1, the stock flow's
# settings), then the encoder pin-skew reading. Scratch under .<name>_work/skew; the .asc and report are deleted.
set -u
R=/home/ron/videomancer-dev; p=$1; s=${2:-1}
K=$R/.putty_work/skew/${p}; mkdir -p $K
source $R/videomancer-sdk/build/oss-cad-suite/environment >/dev/null 2>&1
make -C $R/videomancer-sdk/fpga PROGRAM=$p PROJECT_ROOT=$R/programs/ron/putty/$p/ CONFIG=hd_hdmi BUILD_ROOT=$K/hd_hdmi $K/hd_hdmi/bitstreams/hd_hdmi.json > $K/synth.log 2>&1
echo "synth rc=$?"
o=$K/hd_hdmi_s$s
timeout -k 5 420 nextpnr-ice40 --hx4k --package tq144 --pcf $R/videomancer-sdk/fpga/hardware/rev_b/constraints/pin_map.pcf \
  --freq 74.25 --json $K/hd_hdmi/bitstreams/hd_hdmi.json --asc $o.asc --seed $s --timing-allow-fail \
  --report $o.rpt.json --detailed-timing-report -l $o.log >/dev/null 2>&1
echo "route rc=$?"
grep -a "Max frequency for clock" $o.log | tail -1
python3 $R/tools/hdmi_pin_skew.py $o.rpt.json 2>&1 | tr '\n' ' '; echo
rm -f $o.asc $o.rpt.json $K/hd_hdmi/bitstreams/hd_hdmi.json
