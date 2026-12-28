set -eo pipefail
source "$(dirname "$0")/env.sh"
A=../FA69_ASTRA_REVIEW_20261228
ln -s "$A/causal_observer" .
sed "s|^B=O.parent.*|B=O/'closed/ros_smoke/bag'|" "$A/consume.py" >consume.py
cp "$A/consume.sh" .
bash consume.sh normal 75 26
