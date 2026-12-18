#!/usr/bin/env bash
# Post-fix rerun of the two SIM-8 E5 arms (normal and Kistler +1 m/s) after
# the both-in-tolerance attribution fix. Baseline arms and the pre-fix N_sim8/
# K_sim8 results are kept unchanged for comparison.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/setup.bash"
set -u
ROOT=/home/ltc/flyagle/eskf_localizer
SIM8=/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8
PY=python3
cd "$ROOT"

BAG_FAULT="$SIM8/inputs/kistler_dvx1_64_65"
SRC="$(sed -n 's/^DATA = Path("\(.*\)")$/\1/p' research/sim8/run_closed_loop.py)"

run() {  # tag bag sim8-args...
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

run N_sim8b "$SRC" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
run K_sim8b "$BAG_FAULT" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
echo ALL_DONE
