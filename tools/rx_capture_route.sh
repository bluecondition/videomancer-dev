#!/bin/bash
# rx_capture_route.sh <program_dir> <seed> [config] [out_dir]: decoder input capture windows of one routed build.
# Synthesises the config with the stock make line (cached in <out_dir>/<config>/, locked so parallel runs share it),
# routes it at <seed> with --sdf like the stock Makefile, then writes
#   <out_dir>/<config>_s<seed>.cap   tools/rx_capture.py's per flip-flop table
#   <out_dir>/<config>_s<seed>.sum   Fmax, and for HDMI configs the encoder pin skew (tools/hdmi_pin_skew.py)
# and deletes the asc, sdf and report. Defaults: config hd_hdmi, out_dir .<program>_work/rxcap.
# Several seeds:  seq 2 30 | xargs -P 6 -I{} tools/rx_capture_route.sh programs/ron/foo {}
# Then:           python3 tools/rx_capture.py score --good <good>.cap --bad <bad>.cap <out_dir>/hd_hdmi_s*.cap
# The good / bad reference builds are routed the same way from their own sources (e.g. a git show of the old .vhd
# into a scratch program dir). See CLAUDE.md, "Camera colour can flip with placement".
set -u
R=$(cd "$(dirname "$0")/.." && pwd)
P=$(realpath "$1"); s=$2; cfg=${3:-hd_hdmi}; N=$(basename "$P")
O=$(realpath -m "${4:-$R/.${N}_work/rxcap}"); mkdir -p "$O"
case $cfg in *hdmi) dec=ADV7611;; *) dec=ADV7181C;; esac
case $cfg in sd_*) f=27;; *) f=74.25;; esac
source "$R/videomancer-sdk/build/oss-cad-suite/environment" >/dev/null 2>&1
CORE=$(grep -o '^core *= *"[a-z0-9_]*"' "$P/$N.toml" | grep -o '"[^"]*"' | tr -d '"'); CORE=${CORE:-yuv444_30b}
J=$O/$cfg/bitstreams/$cfg.json
flock "$O/$cfg.lock" bash -c "[ -f '$J' ] || make -C '$R/videomancer-sdk/fpga' VIDEOMANCER_SDK_ROOT='$R/videomancer-sdk' \
  PROJECT_ROOT='$P/' BUILD_ROOT='$O/$cfg' PROGRAM='$N' CONFIG='$cfg' DEVICE=hx4k PACKAGE=tq144 FREQUENCY=$f HARDWARE=rev_b \
  CORE='$CORE' PLATFORM=ice40 HD_CLOCK_DIVISOR=1 '$J' > '$O/$cfg.synth.log' 2>&1" || { echo "$N $cfg SYNTH_FAIL"; exit 1; }
o=$O/${cfg}_s$s
timeout -s KILL 300 nextpnr-ice40 --hx4k --package tq144 --pcf "$R/videomancer-sdk/fpga/hardware/rev_b/constraints/pin_map.pcf" \
  --freq $f --json "$J" --asc "$o.asc" --seed "$s" --timing-allow-fail --sdf "$o.sdf" --report "$o.rpt.json" \
  --detailed-timing-report -l "$o.log" >/dev/null 2>&1
fm=$(grep -a 'Max frequency for clock' "$o.log" | tail -1 | grep -o '[0-9.]* MHz' | head -1)
if [ -s "$o.sdf" ]; then
  python3 "$R/tools/rx_capture.py" table $dec "$o.sdf" > "$o.cap"
  tx=""; [ $dec = ADV7611 ] && tx=$(python3 "$R/tools/hdmi_pin_skew.py" "$o.rpt.json" 2>&1 | grep -o "HDMI hs-clk [^|]*")
  echo "$N $cfg s$s ${fm:-no route} $tx" | tee "$o.sum"
else
  echo "$N $cfg s$s ROUTE_FAIL" | tee "$o.sum"
fi
rm -f "$o.asc" "$o.sdf" "$o.rpt.json"
