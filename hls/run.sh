#!/usr/bin/env bash
# VOLTE HLS flow: ./run.sh <engine|engine_axis|vmotor|vmotor_replay> csim|synth|cosim|impl|package
# Everything runs in place inside hls/:
#   work_<comp>/   Vitis HLS work folders     reports/<comp>/  synthesis / cosim reports
#   ip/            packaged IP (.zip)          logs/            one log per step
# Note: Vitis rejects paths containing spaces, so the project folder must not contain any.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
case "$HERE" in *" "*) echo "ERROR: path contains spaces: $HERE"; exit 1 ;; esac
# Vitis 2026.1: set XILINX_VITIS to the install folder, or source its settings64.sh first.
if ! command -v v++ >/dev/null 2>&1; then
  [ -n "$XILINX_VITIS" ] || { echo "ERROR: v++ not found; set XILINX_VITIS=/path/to/Vitis/2026.1"; exit 1; }
  source "$XILINX_VITIS/settings64.sh" >/dev/null 2>&1 || true
  export PATH="$XILINX_VITIS/bin:$PATH"
fi
COMP=$1; STEP=$2
CFG=hls_$COMP.cfg; WD=work_$COMP; L="$HERE/logs/${COMP}_${STEP}.log"
mkdir -p "$HERE/logs" "$HERE/reports/$COMP" "$HERE/ip"
cd "$HERE"
case "$STEP" in
  csim)    vitis-run --mode hls --csim    --config $CFG --work_dir $WD 2>&1 | tee "$L" ;;
  synth)   v++ -c --mode hls              --config $CFG --work_dir $WD 2>&1 | tee "$L" ;;
  cosim)   vitis-run --mode hls --cosim   --config $CFG --work_dir $WD 2>&1 | tee "$L" ;;
  impl)    vitis-run --mode hls --impl    --config $CFG --work_dir $WD 2>&1 | tee "$L" ;;
  package) vitis-run --mode hls --package --config $CFG --work_dir $WD 2>&1 | tee "$L" ;;
  *) echo "usage: $0 <engine|engine_axis|vmotor|vmotor_replay> csim|synth|cosim|impl|package"; exit 1 ;;
esac
# collect reports and the packaged IP
find $WD -name "*.rpt" -path "*report*" -exec cp {} "$HERE/reports/$COMP/" \; 2>/dev/null || true
find $WD -maxdepth 3 -name "*.zip" -exec cp {} "$HERE/ip/" \; 2>/dev/null || true
