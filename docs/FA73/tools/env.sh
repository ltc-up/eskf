export FA72_DIR=${FA73_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA73}
export OPENBLAS_NUM_THREADS=1
export T=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$FA72_DIR"
source /opt/ros/jazzy/setup.bash
for f in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$f"; done
source "$(sed -n 's/^install=//p' ../FA71_20261228/kin_verify.log|head -1)/local_setup.bash"
