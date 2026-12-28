export D=${FA74_DIR:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74}
export T=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export FA72_DIR="$D"
export OPENBLAS_NUM_THREADS=1
cd "$D"
source /opt/ros/jazzy/setup.bash
for f in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$f"; done
source "$(sed -n 's/^install=//p' build.log|head -1)/local_setup.bash"
