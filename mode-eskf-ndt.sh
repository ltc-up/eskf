#!/usr/bin/env bash
set -Ee -o pipefail

activated=0
observer_handoff_started=0

rollback_output() {
  if (( activated && ! observer_handoff_started )); then
    timeout 3s ros2 service call /trigger_node std_srvs/srv/SetBool \
      '{data: false}' >/dev/null 2>&1 || true
  fi
}

on_error() {
  local status=$1
  local line=$2
  trap - ERR
  echo "[ERROR] Command failed at line ${line} (exit ${status})" >&2
  rollback_output
  exit "$status"
}
trap 'on_error "$?" "$LINENO"' ERR

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [[ -f "$script_dir/../install/setup.bash" ]]; then
  setup="$script_dir/../install/setup.bash"
elif [[ -f "$script_dir/../auto-eagle/install/setup.bash" ]]; then
  setup="$script_dir/../auto-eagle/install/setup.bash"
else
  echo '[ERROR] Workspace install/setup.bash not found' >&2
  exit 1
fi
source "$setup"
set -u

die() {
  echo "[ERROR] $1" >&2
  rollback_output
  exit 1
}

call_service() {
  local service=$1
  local type=$2
  local request=$3
  local label=$4
  local response

  if ! response=$(timeout 5s ros2 service call "$service" "$type" "$request" 2>/dev/null); then
    die "$label service timed out or is unavailable"
  fi
  if ! grep -Eqi 'success[=:][[:space:]]*true' <<<"$response"; then
    die "$label service rejected the request"
  fi
}

check_eskf_publisher() {
  local topic=$1
  local info

  if ! info=$(timeout 4s ros2 topic info -v "$topic" 2>/dev/null); then
    die "Could not inspect $topic"
  fi
  if ! grep -Eq 'Publisher count: 1' <<<"$info" ||
      ! grep -Eqi 'Node name: eskf_localizer' <<<"$info"; then
    die "$topic must have exactly one ESKF publisher"
  fi
}

# Set the heading and select the requested production sensor modes.
call_service /set_ahrs_heading a2rl_ahrs/srv/FloatService \
  '{data: 7.0}' 'AHRS heading'
echo '[OK] AHRS heading'
call_service /set_sensor_modes eskf_localizer/srv/SetSensorModes \
  '{use_lidar_pose: true, use_gnss: 0}' 'Sensor modes'

seed=/localization/pose_twist_fusion_filter/kinematic_state
for topic in "$seed" /localization/twist_estimator/twist_from_ins \
    /localization/acc_lowpass; do
  check_eskf_publisher "$topic"
done

# Ensure the NDT node has subscribed before opening formal ESKF output.
if ! seed_info=$(timeout 5s ros2 topic info -v "$seed" 2>/dev/null); then
  die 'Could not inspect the NDT Seed topic'
fi
if ! grep -Eq 'Subscription count: [1-9]' <<<"$seed_info" ||
    ! grep -Eqi 'ndt_component|ndt_node|lidar_ndt' <<<"$seed_info"; then
  die 'NDT has not subscribed to the ESKF Seed'
fi

# Mark the attempt first: a timed-out response can follow a processed request.
activated=1
call_service /trigger_node std_srvs/srv/SetBool '{data: true}' 'ESKF activation'
echo '[OK] ESKF output activated; NDT Seed subscribed'

# Require a new NDT pose and the resulting healthy closed loop.
if ! timeout 10s ros2 topic echo /localization/ndt_pose \
    geometry_msgs/msg/PoseWithCovarianceStamped --once >/dev/null 2>&1; then
  die 'NDT did not return a pose from the ESKF Seed'
fi

state=''
for _ in {1..12}; do
  state=$(timeout 1s ros2 topic echo /eskf_state std_msgs/msg/String \
    --once 2>/dev/null || true)
  if grep -q 'data: TRACKING' <<<"$state"; then
    break
  fi
  sleep 0.15
done
if ! grep -q 'data: TRACKING' <<<"$state"; then
  die 'NDT did not establish TRACKING'
fi
echo '[OK] NDT update accepted; TRACKING'

# From this point, leave ESKF output on if Observer handoff becomes ambiguous.
observer_handoff_started=1
if ! observer_response=$(timeout 4s ros2 param set /base_observer_node \
    use_ekf true 2>/dev/null); then
  die 'Observer parameter update failed'
fi
if ! grep -Eqi 'set parameter successful|successfully set' <<<"$observer_response"; then
  die 'Observer did not confirm the ESKF source selection'
fi
echo '[OK] Observer selected ESKF'

# Stop initialization helpers only after the Observer has selected ESKF.
for process in ndt_init_guess global_init; do
  pkill -INT -x "$process" 2>/dev/null || true
done
for process in ndt_init_guess global_init; do
  if ! timeout 5s bash -c \
      'while ps -C "$1" -o stat= 2>/dev/null | grep -qv "^ *Z"; do sleep 0.1; done' \
      _ "$process"; then
    die "$process did not exit"
  fi
done

if ! timeout 5s ros2 topic echo "$seed" nav_msgs/msg/Odometry \
    --once >/dev/null 2>&1; then
  die 'ESKF Odometry stopped after helper shutdown'
fi
if ! state=$(timeout 4s ros2 topic echo /eskf_state std_msgs/msg/String \
    --once 2>/dev/null); then
  die '/eskf_state is unavailable'
fi
if ! grep -q 'data: TRACKING' <<<"$state"; then
  die 'ESKF left TRACKING after helper shutdown'
fi
echo '[STATE] TRACKING'
echo '[OK] ESKF NDT mode active'
