#!/usr/bin/env bash
set -euo pipefail
ROOT=/home/ltc/flyagle/eskf_localizer
ARCHIVE=/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05
SOURCE=/home/ltc/flyagle/analyzer/lidar_ndt/audits/native_covariance_20261024/frozen
MANIFEST=$SOURCE/manifest.json
GROUP=${1:?G0/G1/G2}
TAG=${2:-frozen_loop8_899}
case "$GROUP" in
  G0) CONFIG=$ROOT/research/i10p2/config/G0_cuda_ndt.yaml ;;
  G1) CONFIG=$ROOT/research/i10p2/config/G1_small_gicp_omp4.yaml ;;
  G2) CONFIG=$ROOT/research/i10p2/config/G2_far_cuda_gicp.yaml ;;
  *) echo "unknown group $GROUP" >&2; exit 2 ;;
esac
if [[ -n "${3:-}" ]]; then CONFIG=$3; fi
RUN=$ARCHIVE/benchmarks/${GROUP}_${TAG}
mkdir -p "$RUN/profile"
cp "$CONFIG" "$RUN/frontend_config.yaml"
source "$ROOT/research/i10p2/source_overlay.bash"
export ROS_DOMAIN_ID=171
ros2 pkg prefix lidar_ndt | tee "$RUN/lidar_prefix.txt"
setsid ros2 launch lidar_ndt lidar_ndt_only.launch.py use_sim_time:=false config_file:="$CONFIG" log_dir:="$RUN/profile" publish_atomic_match:=true atomic_match_topic:=/localization/lidar_match > "$RUN/frontend.log" 2>&1 &
LAUNCH_PID=$!
PIDSTAT_PID=
cleanup() {
  if [[ -n "$PIDSTAT_PID" ]]; then kill "$PIDSTAT_PID" 2>/dev/null || true; fi
  kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  for _ in $(seq 1 15); do
    kill -0 "$LAUNCH_PID" 2>/dev/null || break
    sleep 1
  done
  kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
  kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
# Wait for map construction and DDS discovery before publishing the first scan.
sleep 35
COMPONENT_PID=$(pgrep -P "$LAUNCH_PID" | head -n 1 || true)
if [[ -n "$COMPONENT_PID" ]] && command -v pidstat >/dev/null; then
  pidstat -h -u -r -p "$COMPONENT_PID" 1 > "$RUN/pidstat.log" 2>&1 & PIDSTAT_PID=$!
fi
python3 "$ROOT/research/i10p2/publish_frozen_scans.py" --manifest "$MANIFEST" --scan-dir "$SOURCE" --rate 20 > "$RUN/publisher.log" 2>&1
# Every input scan has already received an atomic same-Header match ACK.
# Stop the component before counting: the profiler flushes its final records on shutdown.
cleanup
trap - EXIT INT TERM
if [[ -n "$PIDSTAT_PID" ]]; then kill "$PIDSTAT_PID" 2>/dev/null || true; wait "$PIDSTAT_PID" 2>/dev/null || true; fi
PROFILE=$(find "$RUN/profile" -maxdepth 1 -name '*.csv' -print -quit)
COUNT=0
if [[ -n "$PROFILE" && -f "$PROFILE" ]]; then COUNT=$(($(wc -l < "$PROFILE") - 1)); fi
UNIQUE=0
if [[ $COUNT -gt 0 ]]; then UNIQUE=$(tail -n +2 "$PROFILE" | cut -d, -f1 | sort -u | wc -l); fi
if [[ $COUNT -eq 899 && $UNIQUE -eq 899 ]]; then
  printf 'finished %s with %s unique profiler records\n' "$GROUP" "$UNIQUE" | tee "$RUN/COMPLETE"
else
  printf 'incomplete %s with %s records (%s unique)\n' "$GROUP" "$COUNT" "$UNIQUE" | tee "$RUN/INCOMPLETE"
  exit 3
fi
