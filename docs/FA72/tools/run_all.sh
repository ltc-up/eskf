#!/usr/bin/env bash
set -eo pipefail
TOOLS=$(cd "$(dirname "$0")" && pwd)
export FA72_DIR=${FA72_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228}
export OPENBLAS_NUM_THREADS=1
python3 "$TOOLS/prepare_publish.py"
source /opt/ros/jazzy/setup.bash
for file in "$FA72_DIR"/../../../eskf_build/install/messages/*/share/*/package.bash; do source "$file"; done
source "$(sed -n 's/^install=//p' "$FA72_DIR/../FA71_20261228/kin_verify.log"|head -1)/local_setup.bash"
source "$HOME/flyagle/auto-eagle/install/local_setup.bash"
python3 "$TOOLS/build_publish.py"
for k in sim_closed fault l44 l7; do
 bash "$TOOLS/run_publish.sh" "$k" > "$FA72_DIR/${k}_publish.log" 2>&1
 (cd "$FA72_DIR"; python3 ../FA57_20261227/parse.py "${k}_pub")
 python3 "$TOOLS/clone_diag.py" "$k" > "$FA72_DIR/${k}_clone.log" 2>&1
done
python3 "$TOOLS/check_replay.py"
python3 "$TOOLS/numeric_check.py" > "$FA72_DIR/NUMERICAL_CHECKS.json"
python3 "$TOOLS/native_check.py" > "$FA72_DIR/NATIVE_NUMERICAL_CHECKS.json"
python3 "$TOOLS/measure.py"
python3 "$TOOLS/velocity_budget.py"
python3 "$TOOLS/ndt_analysis.py"
python3 "$TOOLS/interpret.py"
python3 "$TOOLS/visualize.py"
python3 "$TOOLS/validate.py"
python3 "$TOOLS/make_checksums.py"
