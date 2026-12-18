#!/usr/bin/env bash
# Final-build rerun of the three SIM-8 E5 arms. The earlier N_sim8b arm was
# produced before the 0.5 s endpoint-integration fix, so all three arms are
# rerun here against one binary built after every SIM-8 source change.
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
BAG_FAULT2="$SIM8/inputs/kistler_dvx1_68_69"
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

run N_sim8c "$SRC" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
run K_sim8c "$BAG_FAULT" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
run K2_sim8c "$BAG_FAULT2" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
echo ALL_DONE
