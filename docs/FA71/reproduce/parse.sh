#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
for file in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$file"; done
source "$(sed -n 's/^install=//p' kin_verify.log|head -1)/local_setup.bash"
for k in sim_closed fault l44 l7; do python3 ../FA57_20261227/parse.py "${k}_trace"; done
