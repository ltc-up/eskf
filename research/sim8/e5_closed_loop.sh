#!/usr/bin/env bash
# SIM-8 §4.3 closed-loop comparison: normal and Kistler +1 m/s 1 s arms,
# baseline vs final candidate (B5 = C1 + V1 fallback + C2), one player and
# one initialization per run, all on domain 192 with the SIM-8 install overlay.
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
if [ ! -f "$BAG_FAULT/sim7_closed_loop_input.json" ]; then
  $PY research/sim7/prepare_closed_loop_input.py \
    --source "$SIM8/../SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag" \
    --out "$BAG_FAULT" --duration-s 110 --fault-start-s 64 --fault-end-s 65 --dvx 1.0
fi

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

SRC="$(sed -n 's/^DATA = Path("\(.*\)")$/\1/p' research/sim8/run_closed_loop.py)"
run N_base "$SRC"
run N_sim8 "$SRC" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
run K_base "$BAG_FAULT"
run K_sim8 "$BAG_FAULT" --sim8 --sim8-motion --sim8-fallback --sim8-recovery
echo ALL_DONE
