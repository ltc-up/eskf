#!/usr/bin/env bash
set -euo pipefail
SOURCE=/home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_fusion_undistorition
ARCHIVE='/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1'
STAGED="$ARCHIVE/staging/lidar_fusion_undistorition"
RESEARCH=/home/ltc/flyagle/eskf_localizer/research/sim1
mkdir -p "$ARCHIVE/staging"
if [[ -e "$STAGED" ]]; then
  echo "Staged source already exists: $STAGED" >&2
  exit 1
fi
cp -a "$SOURCE" "$STAGED"
cp "$RESEARCH/lidar_fusion_sim.yaml" "$STAGED/config/lidar_fusion_undistorition_param.yaml"
patch -d "$STAGED" -p1 < "$RESEARCH/patches/fusion_qos.patch"
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
colcon build --packages-select lidar_fusion_undistorition --base-paths "$ARCHIVE/staging" \
  --build-base "$ARCHIVE/build_fusion" --install-base "$ARCHIVE/install_fusion" \
  --log-base "$ARCHIVE/log_fusion" --cmake-args -DCMAKE_BUILD_TYPE=Release
