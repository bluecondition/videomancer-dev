#!/bin/bash
# Standalone yosys synthesis of ATTRACT (program only, no core) for a quick
# compile check and size ranking.  Full fit = ./build_programs.sh ron attract.
ROOT=/home/ron/videomancer-dev; S=$ROOT/videomancer-sdk/fpga; G=$ROOT/programs/ron/attract
W=$HOME/.attract_work/synth; mkdir -p $W && cd $W && rm -f *.cf
source $ROOT/videomancer-sdk/build/oss-cad-suite/environment 2>/dev/null
F="$S/common/rtl/core_config/hd_analog_pkg.vhd $S/common/rtl/video_timing/video_timing_pkg.vhd $S/common/rtl/video_sync/video_sync_pkg.vhd $S/common/rtl/dsp/edge_detector.vhd $S/common/rtl/video_sync/video_field_detector.vhd $S/common/rtl/video_timing/video_timing_generator.vhd $S/common/rtl/video_sync/video_sync_pkg.vhd $S/common/rtl/video_stream/video_stream_pkg.vhd $S/core/rtl/core_pkg.vhd $S/core/yuv444_30b/rtl/core_select_pkg.vhd $S/core/rtl/program_top.vhd $G/attract_pkg.vhd $G/attract_patrom.vhd $G/attract_coderom.vhd $G/attract.vhd"
timeout 1800 yosys -m ghdl -p "ghdl --std=08 $F -e program_top; synth_ice40 -top program_top; stat" > syn.log 2>&1
echo "exit $?"; grep -in "error" syn.log | head -8
sed -n '/Printing statistics/,$p' syn.log | grep -E "SB_LUT4|SB_CARRY|SB_DFF|SB_RAM" | head -12
echo "emulate_transparency: $(grep -c emulate_transparency syn.log)"
