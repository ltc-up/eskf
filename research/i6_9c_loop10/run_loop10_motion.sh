#!/usr/bin/env bash
set -euo pipefail

MODE=${1:?usage: run_loop10_motion.sh A|B|ABC|AB4|ABCD [TAG] [DURATION] [START_OFFSET]}
TAG=${2:-gps_off_350_475}
DURATION=${3:-125}
START_OFFSET=${4:-350}
[[ "$MODE" == A || "$MODE" == B || "$MODE" == ABC || "$MODE" == AB4 || "$MODE" == ABCD ]] || { echo 'MODE must be A, B, ABC, AB4, or ABCD' >&2; exit 2; }
[[ "$DURATION" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo 'DURATION must be seconds' >&2; exit 2; }
[[ "$START_OFFSET" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo 'START_OFFSET must be seconds' >&2; exit 2; }

ROOT=/home/ltc/flyagle/auto-eagle
BASE_RESEARCH=$ROOT/src/a2rl_localization/eskf_localizer/research/i6_9b_loop10
RESEARCH=$ROOT/src/a2rl_localization/eskf_localizer/research/i6_9c_loop10
I61=$ROOT/src/a2rl_localization/eskf_localizer/research/i6_1bc
I64=$ROOT/src/a2rl_localization/eskf_localizer/research/i6_4_loop44
A_BASE_RUN=$BASE_RESEARCH/runs/A_gps_off_0_600_retry4
B_BASE_RUN=$BASE_RESEARCH/runs/B_gps_off_0_600_map1224
BAG=/media/ltc/T7/loop10_loc
MAP=/home/ltc/flyagle/data/map_data/map_1224.pcd
GLOBAL_INIT_YAML=$ROOT/src/a2rl_localization/global_init/config/global_init_param.yaml
NDT_YAML_SOURCE=$ROOT/src/a2rl_localization/lidar_ndt/config/lidar_ndt_param.yaml
OUT=${I7_OUT_DIR:-$RESEARCH/runs/${MODE}_${TAG}}
mkdir -p "$OUT/config" "$OUT/telemetry" "$OUT/ndt_profile"
if [[ -e "$OUT/COMPLETE" || -e "$OUT/run_environment.txt" ]]; then
  echo "Refusing to overwrite existing run: $OUT" >&2; exit 2
fi

if [[ "$MODE" == A ]]; then
  cp "$A_BASE_RUN/config/ndt.yaml" "$OUT/config/ndt.yaml"
  cp "$A_BASE_RUN/config/ekf.yaml" "$OUT/config/ekf.yaml"
  FILTER_CONFIG="$OUT/config/ekf.yaml"
  LAUNCH=$BASE_RESEARCH/loop10_ekf.launch.py
else
  cp "$B_BASE_RUN/config/ndt.yaml" "$OUT/config/ndt.yaml"
  cp "$B_BASE_RUN/config/eskf.yaml" "$OUT/config/eskf.yaml"
  FILTER_CONFIG="$OUT/config/eskf.yaml"
  if [[ "$MODE" == ABC || "$MODE" == AB4 || "$MODE" == ABCD ]]; then
    python3 - "$OUT/config/eskf.yaml" "$OUT/event_trace.csv" "$BAG/metadata.yaml" "$MODE" <<'PY'
import sys, yaml
path = sys.argv[1]
with open(path) as f:
    data = yaml.safe_load(f)
params = data.setdefault('/**', {}).setdefault('ros__parameters', {})
params.setdefault('output', {})['mode'] = sys.argv[4]
if sys.argv[4] == 'AB4':
    bag_start = int(yaml.safe_load(open(sys.argv[3]))['rosbag2_bagfile_information']['starting_time']['nanoseconds_since_epoch'])
    params.setdefault('research', {})['event_trace_path'] = sys.argv[2]
    params['research']['event_trace_start_ns'] = bag_start + int(920e9)
    params['research']['event_trace_end_ns'] = bag_start + int(1160e9)
with open(path, 'w') as f:
    yaml.safe_dump(data, f, sort_keys=False)
PY
  fi
  LAUNCH=$BASE_RESEARCH/loop10_eskf.launch.py
fi
READY='LocalMapManager started'
cp "$B_BASE_RUN/config/global_init.yaml" "$OUT/config/global_init.yaml"
cp "$B_BASE_RUN/config/deskew.yaml" "$OUT/config/deskew.yaml"
cp "$GLOBAL_INIT_YAML" "$OUT/config/global_init_source_before.yaml"
cp "$NDT_YAML_SOURCE" "$OUT/config/ndt_source_before.yaml"

{
  echo "mode=$MODE"; echo "tag=$TAG"; echo "bag=$BAG/loop10_loc_0.mcap"; echo "duration=$DURATION"
  echo "playback=rate 1, start offset $START_OFFSET, duration $DURATION, clock 200Hz; initialized from real sensor stream after seek"
  echo "map=$MAP"; echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1}"; echo "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
  echo "branch=$(git -C "$ROOT" branch --show-current)"; echo "head=$(git -C "$ROOT" rev-parse HEAD)"
  sha256sum "$MAP" "$OUT/config/ndt.yaml" "$OUT/config/global_init.yaml" "$OUT/config/deskew.yaml" \
    "$FILTER_CONFIG" 2>/dev/null || true
} > "$OUT/run_environment.txt"

set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
source "${I7_INSTALL:-/tmp/i7_install}/setup.bash"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1} RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_HOME="$OUT/ros_home" ROS_LOG_DIR="$OUT/ros_log"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"

PIDS=(); PLAYER_PID=; RECORDER_PID=; ACTIVATOR_PID=; RESOURCE_PID=; RESTORED=0
restore_source_configs() {
  if [[ "$RESTORED" -eq 0 ]]; then
    cp "$OUT/config/global_init_source_before.yaml" "$GLOBAL_INIT_YAML"
    cp "$OUT/config/ndt_source_before.yaml" "$NDT_YAML_SOURCE"
    RESTORED=1
  fi
}
cleanup() {
  restore_source_configs
  [[ -n "$RECORDER_PID" ]] && kill -INT "$RECORDER_PID" 2>/dev/null || true
  [[ -n "$PLAYER_PID" ]] && kill -INT "$PLAYER_PID" 2>/dev/null || true
  [[ -n "$PLAYER_PID" ]] && kill -INT -- "-$PLAYER_PID" 2>/dev/null || true
  [[ -n "$ACTIVATOR_PID" ]] && kill "$ACTIVATOR_PID" 2>/dev/null || true
  [[ -n "$RESOURCE_PID" ]] && kill -INT "$RESOURCE_PID" 2>/dev/null || true
  for pid in "${PIDS[@]:-}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 2
  [[ -n "$RECORDER_PID" ]] && wait "$RECORDER_PID" 2>/dev/null || true
  for pid in "${PIDS[@]:-}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

# global_init reads this compile-time source path; swap its YAML only until the
# node has loaded the exact same frozen Loop8 map_1224 configuration.
cp "$OUT/config/global_init.yaml" "$GLOBAL_INIT_YAML"
cp "$OUT/config/ndt.yaml" "$NDT_YAML_SOURCE"
if [[ "$MODE" == A ]]; then
  setsid --wait ros2 launch "$LAUNCH" \
    ndt_config:="$OUT/config/ndt.yaml" ekf_config:="$OUT/config/ekf.yaml" \
    deskew_config:="$OUT/config/deskew.yaml" ndt_log_dir:="$OUT/ndt_profile" use_sim_time:=true \
    > "$OUT/stack.log" 2>&1 &
else
  setsid --wait ros2 launch "$LAUNCH" \
    ndt_config:="$OUT/config/ndt.yaml" eskf_config:="$OUT/config/eskf.yaml" \
    deskew_config:="$OUT/config/deskew.yaml" ndt_log_dir:="$OUT/ndt_profile" use_sim_time:=true \
    > "$OUT/stack.log" 2>&1 &
fi
PIDS+=("$!")
# Record host/process scheduling load during the long, single-pass capture.
pidstat -u -d -w 1 > "$OUT/resource_pidstat.log" 2>&1 &
RESOURCE_PID=$!
ready=0
for _ in $(seq 1 240); do
  if rg -q "$READY" "$OUT/stack.log"; then ready=1; break; fi
  if ! kill -0 "${PIDS[-1]}" 2>/dev/null; then break; fi
  sleep 1
done
if [[ "$ready" != 1 ]]; then
  echo "Localization stack failed readiness: $READY" >&2
  tail -100 "$OUT/stack.log" >&2 || true
  exit 1
fi
sleep 3
restore_source_configs

if [[ "$MODE" == A ]]; then
  ros2 service call /set_ahrs_heading a2rl_ahrs/srv/FloatService "{data: 7.0}" > "$OUT/ekf_heading.log" 2>&1
  ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}" > "$OUT/ekf_trigger.log" 2>&1
  ros2 param set /ekf_converter filter_inited true > "$OUT/ekf_inited.log" 2>&1
  ros2 service call /set_sensor_modes ekf_localizer/srv/SetSensorModes \
    "{use_ndt: 1, use_lio: 0, use_gps: 0}" > "$OUT/ekf_modes.log" 2>&1
fi

if [[ "$MODE" == AB4 || "$MODE" == ABCD ]]; then
  I7_CANDIDATES='b_delay_0ms,c_tau20_delay_0ms,c_tau50_delay_0ms,d_joint_tau50_delay_0ms' \
    setsid --wait python3 "$BASE_RESEARCH/loop10_recorder.py" --out "$OUT/telemetry" > "$OUT/recorder.log" 2>&1 &
else
  setsid --wait python3 "$BASE_RESEARCH/loop10_recorder.py" --out "$OUT/telemetry" > "$OUT/recorder.log" 2>&1 &
fi
RECORDER_PID=$!
sleep 2
kill -0 "$RECORDER_PID"
ros2 topic info /localization/deskew/pose -v > "$OUT/deskew_pose_publishers.txt"
rg -q 'Publisher count: 1' "$OUT/deskew_pose_publishers.txt"
if [[ "$MODE" == A ]]; then
  ros2 topic info /localization/wheel_velocity -v > "$OUT/wheel_velocity_publishers.txt"
  rg -q 'Publisher count: 1' "$OUT/wheel_velocity_publishers.txt"
fi

TOPICS=(
  /vectornav/raw/attitude /vectornav/raw/common /vectornav/raw/gps /vectornav/raw/gps2
  /vectornav/raw/imu /vectornav/raw/ins /sensor/bosch/imu /sensor/kistler/measurement /sensor/kistler/status
  /sensor/lidar_front/points /sensor/lidar_left/points /sensor/lidar_right/points
  /vehicle/eav26_bsu/wheels_speed
)
printf 'ros2 bag play %q --start-offset %q --playback-duration %q --rate 1 --clock 200 --topics' \
  "$BAG" "$START_OFFSET" "$DURATION" > "$OUT/bag_command.txt"
printf ' %q' "${TOPICS[@]}" >> "$OUT/bag_command.txt"
printf '\n' >> "$OUT/bag_command.txt"
setsid --wait ros2 bag play "$BAG" --start-offset "$START_OFFSET" --playback-duration "$DURATION" \
  --rate 1 --clock 200 --topics "${TOPICS[@]}" > "$OUT/bag.log" 2>&1 &
PLAYER_PID=$!
if [[ "$MODE" != A ]]; then
  (
    for _ in $(seq 1 240); do
      # NDT needs the ESKF pose stream to produce the first LiDAR update, so
      # waiting for TRACKING here creates a circular startup dependency.
      # Manual activation is valid from INITIALIZED once IMU and velocity are
      # fresh; the StateMachine keeps first-position health separate.
      if rg -q 'ESKF_INITIALIZED stamp_ns=' "$OUT/stack.log"; then
        response=$(ros2 service call /eskf_i6/trigger_node std_srvs/srv/SetBool \
          "{data: true}" 2>&1 || true)
        printf '%s\n' "$response"
        if rg -q 'success=True|success: true' <<<"$response"; then exit 0; fi
      fi
      sleep 0.5
    done
    echo 'ESKF publication activation never succeeded after initialization' >&2
    exit 1
  ) > "$OUT/eskf_trigger.log" 2>&1 &
  ACTIVATOR_PID=$!
fi
wait "$PLAYER_PID"
PLAYER_PID=
sleep 2
kill -INT "$RECORDER_PID" 2>/dev/null || true
wait "$RECORDER_PID" 2>/dev/null || true
RECORDER_PID=
if [[ -n "$ACTIVATOR_PID" ]]; then
  wait "$ACTIVATOR_PID"
  ACTIVATOR_PID=
  rg -q 'success=True|success: true' "$OUT/eskf_trigger.log" || { echo 'ESKF publication activation failed' >&2; exit 1; }
fi
python3 - "$BAG/metadata.yaml" "$OUT/telemetry/clock.csv.gz" "$DURATION" "$START_OFFSET" "$OUT" <<'PY'
import csv, gzip, sys, yaml
start = int(yaml.safe_load(open(sys.argv[1]))['rosbag2_bagfile_information']['starting_time']['nanoseconds_since_epoch'])
start_ns = int(float(sys.argv[4]) * 1e9)
duration_ns = int(float(sys.argv[3]) * 1e9)
with gzip.open(sys.argv[2], 'rt') as f:
    rows = csv.reader(f)
    next(rows, None)
    last = None
    for row in rows:
        if len(row) > 1:
            try: last = int(row[1])
            except ValueError: pass
if last is None or last < start + start_ns + duration_ns - 1_000_000_000:
    open(sys.argv[5] + "/INCOMPLETE", "w").write(f"clock_end_ns={last} expected_at_least={start + start_ns + duration_ns - 1_000_000_000}\n")
    raise SystemExit("bag playback did not reach requested duration")
PY
touch "$OUT/COMPLETE"
echo "Completed $MODE Loop10 short run: $OUT"
