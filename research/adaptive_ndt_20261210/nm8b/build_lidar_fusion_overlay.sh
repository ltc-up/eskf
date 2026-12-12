#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
phase_root="${1:?pass NM8-B external result root}"
production_source="/home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_fusion_undistorition"
copy_root="${phase_root}/fusion_overlay_src"
package_copy="${copy_root}/lidar_fusion_undistorition"

if [[ -e "${package_copy}" ]]; then
  echo "refusing to overwrite ${package_copy}" >&2
  exit 2
fi
mkdir -p "${copy_root}"
cp -a "${production_source}" "${package_copy}"
python3 - "${package_copy}/CMakeLists.txt" "${repo_root}/research/sim1/lidar_fusion_sim.yaml" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
old = 'set(YAML_PATH ${CMAKE_CURRENT_SOURCE_DIR}/config/lidar_fusion_undistorition_param.yaml)'
new = f'set(YAML_PATH {sys.argv[2]})'
if old not in s:
    raise SystemExit('expected YAML_PATH assignment not found')
p.write_text(s.replace(old, new, 1))
PY
python3 - "${package_copy}/src/lidar_fusion_undis_node.cpp" <<'PY'
from pathlib import Path
import sys
p = Path(sys.argv[1])
s = p.read_text()
old = 'uint32_t queue = 10;\n  rclcpp::QoS qos = rclcpp::QoS(queue);'
new = 'uint32_t queue = 10;\n  rclcpp::QoS qos = rclcpp::QoS(queue).best_effort();'
if old not in s:
    raise SystemExit('expected message_filters lidar QoS declaration not found')
p.write_text(s.replace(old, new, 1))
PY

set +u
source /home/ltc/flyagle/auto-eagle/install/setup.bash
set -u
colcon build --base-paths "${copy_root}" \
  --build-base "${phase_root}/build_fusion" \
  --install-base "${phase_root}/install_fusion" \
  --packages-select lidar_fusion_undistorition \
  --event-handlers console_direct+
