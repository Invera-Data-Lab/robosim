#!/bin/sh
# Refresh RoboSim's copies of shared code from the perabots project (when this repo sits at perabots/robosim, or
# PERABOTS=<path>). The originals there are the ones to edit; these copies make this repo build on its own.
set -e
HERE=$(cd "$(dirname "$0")/.." && pwd)
SRC=${PERABOTS:-$(cd "$HERE/.." && pwd)}
[ -f "$SRC/common/diag/pbdiag.yaml" ] || { echo "perabots project not found at $SRC (set PERABOTS=<path>)"; exit 1; }
D="$HERE/third_party/pbdp/diag"; mkdir -p "$D" "$HERE/third_party/sim_engine" "$HERE/cad/chassis" "$HERE/cad/chassis_optimized" "$HERE/cad/lidar_rnd" "$HERE/tools/circuit"
for f in pbdiag.yaml gen_pbdiag.py pbdiag_dict.hpp pbdiag_dict.json pbdiag_codec.hpp pbdp.py PROTOCOL.md; do cp "$SRC/common/diag/$f" "$D/"; done
cp "$SRC/stm32h7/app/diag/pbdiag_service.hpp" "$D/"
cp "$SRC/cad/sim/sim_engine.js" "$SRC/cad/sim/robot_design5l.js" "$HERE/third_party/sim_engine/"
for f in fasteners layouts make_chassis make_top_cover; do cp "$SRC/cad/chassis/$f.py" "$HERE/cad/chassis/"; done
for f in make_design5_lidar export_robot_package; do cp "$SRC/cad/chassis_optimized/$f.py" "$HERE/cad/chassis_optimized/"; done
for f in make_lidar mass_props; do cp "$SRC/cad/lidar_rnd/$f.py" "$HERE/cad/lidar_rnd/"; done
cp "$SRC/tools/circuit/board_dot.json" "$HERE/tools/circuit/"
echo "synced from $SRC"
