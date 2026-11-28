#!/usr/bin/env bash

SCRIPT_PATH=$(readlink -f "$0")
SCRIPT_DIR=$(dirname "$SCRIPT_PATH")
ROS2_WS=$(dirname "$SCRIPT_DIR")

if ! source "$ROS2_WS/install/setup.bash"; then
  echo "[ERROR] Could not load the ROS 2 workspace environment"
  exit 1
fi

call_service() {
  local label="$1"
  local success_pattern="$2"
  shift 2
  local response

  if ! response=$(timeout 5s "$@" 2>&1); then
    echo "[ERROR] $label service call failed: $response"
    return 1
  fi
  if ! grep -Eqi "$success_pattern" <<<"$response"; then
    echo "[ERROR] $label request rejected: $response"
    return 1
  fi
}

call_service "AHRS heading" 'success[=:][[:space:]]*true' \
  ros2 service call /set_ahrs_heading a2rl_ahrs/srv/FloatService "{data: 7.0}" || exit 1
echo "[OK] AHRS heading set"

call_service "Sensor mode" 'success[=:][[:space:]]*true' \
  ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes \
  "{use_lidar_pose: true, use_gnss: 0}" || exit 1
echo "[OK] LiDAR pose selected; GNSS disabled"

call_service "ESKF activation" 'success[=:][[:space:]]*true' \
  ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}" || exit 1
echo "[OK] ESKF output activated"

sleep 1s
pkill -2 ndt_init_guess 2>/dev/null || true
pkill -2 global_init 2>/dev/null || true

call_service "Observer source" 'set parameter successful|successfully set' \
  ros2 param set /base_observer_node use_ekf true || exit 1
echo "[OK] Observer selected ESKF"

if ! state=$(timeout 5s ros2 topic echo /eskf_state std_msgs/msg/String \
    --once 2>&1); then
  echo "[ERROR] /eskf_state unavailable"
  exit 1
fi
printf '%s\n' "$state"
