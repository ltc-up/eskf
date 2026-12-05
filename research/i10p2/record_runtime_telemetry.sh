#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 3 ]]; then
  echo "usage: record_runtime_telemetry.sh <run-directory> <duration-seconds> <pid[,pid...]>" >&2
  exit 2
fi
run_dir=$1
duration_s=$2
pid_list=$3
mkdir -p "$run_dir"
timeout "$duration_s" nvidia-smi -lms 500 \
  --query-gpu=timestamp,name,utilization.gpu,memory.used,power.draw,temperature.gpu \
  --format=csv > "$run_dir/gpu_util.csv" 2> "$run_dir/gpu_util.err" &
gpu_pid=$!
set +e
timeout "$duration_s" pidstat -h -u -r -d -p "$pid_list" 1 > "$run_dir/process_pidstat.log" 2>&1
cpu_rc=$?
wait "$gpu_pid"
gpu_rc=$?
set -e
printf 'pidstat_rc=%s\nnvidia_smi_rc=%s\n' "$cpu_rc" "$gpu_rc" > "$run_dir/telemetry_status.txt"
