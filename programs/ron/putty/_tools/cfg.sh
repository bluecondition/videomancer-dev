#!/bin/bash
# cfg.sh <name> <config>: one config the way the stock Makefile builds it (its seeds, its 300 s limit), in a scratch folder; prints cells, RAM and the last Fmax
R=/home/ron/videomancer-dev; n=$1; c=$2; O=$R/.putty_work/abl/cfg_$n.$c
source $R/videomancer-sdk/build/oss-cad-suite/environment >/dev/null 2>&1
rm -rf $O; mkdir -p $O
make -C $R/videomancer-sdk/fpga PROGRAM=$n PROJECT_ROOT=$R/programs/ron/putty/$n/ CONFIG=$c BUILD_ROOT=$O > $O.log 2>&1; rc=$?
echo "$n $c rc $rc cells $(grep -a 'ICESTORM_LC:' $O.log | tail -1 | awk '{print $3}') ram $(grep -a 'ICESTORM_RAM:' $O.log | tail -1 | awk '{print $3}') $(grep -a 'Max frequency for clock' $O.log | tail -1 | sed 's/^.*clk/clk/') $(grep -a -c 'failed or exceeded' $O.log) seeds failed"
rm -rf $O
