#!/bin/bash
# pack.sh <program dir> [config]: full-chip synthesis of one config, then pack-only; prints logic cells and block RAM (nothing is routed)
R=/home/ron/videomancer-dev; D=$(realpath "$1"); n=$(basename "$D"); c=${2:-hd_analog}; O=$R/.putty_work/abl/$n.$c.$$
source $R/videomancer-sdk/build/oss-cad-suite/environment >/dev/null 2>&1
mkdir -p $O; J=$O/bitstreams/$c.json
make -C $R/videomancer-sdk/fpga PROGRAM=$n PROJECT_ROOT=$D/ CONFIG=$c BUILD_ROOT=$O $J > $R/.putty_work/abl/$n.$c.synth.log 2>&1 || { grep -a -i "error" $R/.putty_work/abl/$n.$c.synth.log | head; rm -rf $O; exit 1; }
nextpnr-ice40 --hx4k --package tq144 --pcf $R/videomancer-sdk/fpga/hardware/rev_b/constraints/pin_map.pcf --json $J --pack-only -l $O/pack.log >/dev/null 2>&1
echo "$n $c cells $(grep -a 'ICESTORM_LC:' $O/pack.log | tail -1 | awk '{print $3}') ram $(grep -a 'ICESTORM_RAM:' $O/pack.log | tail -1 | awk '{print $3}') bypass $(grep -a -c emulate_transparency $R/.putty_work/abl/$n.$c.synth.log) twins $(python3 $HOME/czartroniks_port/tools/dupin.py $J | grep -v 'u_core_top.sync_out_gen' | grep -c 'dup inputs\|I0==I1')"
python3 $HOME/czartroniks_port/tools/dupin.py $J | grep 'dup inputs\|I0==I1' | sed 's/u_core_top.program_top_inst.//g' | cut -c1-150 | head -12
rm -rf $O
