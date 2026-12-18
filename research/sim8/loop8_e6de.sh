#!/usr/bin/env bash
# E6d/E6e: Loop8 19.3 Hz window. Normal arm for false-attribution rate, and
# Kistler +1 m/s arm for detection. Sigma floor 0.10 keeps the NDT window
# mapping stationary when the NDT drops to 19-ish Hz.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/setup.bash"
set -u
ROOT=/home/ltc/flyagle/eskf_localizer
SIM8=/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8
PY=python3
cd "$ROOT"

NORM="$SIM8/inputs/loop8_norm_1802_60"
FAULT="$SIM8/inputs/loop8_kistler1_1802_60"
BAG_FULL=/media/ltc/T7/loop8_loc
RUNROOT="$SIM8/loop8"

run() {
  local tag=$1 bag=$2; shift 2
  if [ -f "$RUNROOT/$tag/COMPLETE" ]; then
    echo "skip $tag (already complete)"
    return
  fi
  echo "=== $tag ==="
  $PY research/sim8/run_loop8_window.py --tag "$tag" --bag "$bag" \
    --pose-bag "$BAG_FULL" --domain 167 --sim8-sigma-floor 0.10 "$@"
  $PY research/sim8/analyze_sim8_loop.py --run "$RUNROOT/$tag" \
    --no-gt --out "$RUNROOT/$tag/score.json" \
    > "$RUNROOT/$tag/score.log" 2>&1
  $PY research/sim8/audit_loop8_motion.py --run "$RUNROOT/$tag" \
    --out "$RUNROOT/$tag/motion_audit.json" \
    > "$RUNROOT/$tag/motion_audit.log" 2>&1
  echo "=== $tag done ==="
}

run L8_base "$NORM"
run L8_sim8 "$NORM" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
run L8K_base "$FAULT"
run L8K_sim8 "$FAULT" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
echo ALL_DONE
