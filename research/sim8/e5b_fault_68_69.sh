#!/usr/bin/env bash
# Supplementary E5 arm on a stable ~21 m/s segment (rel 68-69 s) where the NDT
# 0.5 s motion is consistent with both velocity sources in the normal arm.
# The main 64-65 s arm is an AMBIGUOUS boundary: NDT itself is off by ~1 m/s,
# so no attribution is possible there. This arm shows that when the motion
# evidence is clean, a +1 m/s Kistler step is detected and vetoed.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/setup.bash"
set -u
ROOT=/home/ltc/flyagle/eskf_localizer
SIM8=/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8
PY=python3
cd "$ROOT"

BAG_FAULT="$SIM8/inputs/kistler_dvx1_68_69"

run() {
  local tag=$1 bag=$2; shift 2
  if [ -f "$SIM8/closed_loop/$tag/COMPLETE" ]; then
    echo "skip $tag (already complete)"
    return
  fi
  echo "=== $tag ==="
  $PY research/sim8/run_closed_loop.py --tag "$tag" --bag "$bag" \
    --duration 100 --domain 192 "$@"
  $PY research/sim8/analyze_sim8_loop.py --run "$SIM8/closed_loop/$tag" \
    --out "$SIM8/closed_loop/$tag/score.json" > "$SIM8/closed_loop/$tag/score.log" 2>&1
  echo "=== $tag done ==="
}

run K2_base "$BAG_FAULT"
run K2_sim8 "$BAG_FAULT" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
echo ALL_DONE
