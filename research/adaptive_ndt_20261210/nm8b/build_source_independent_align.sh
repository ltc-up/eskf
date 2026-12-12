#!/usr/bin/env bash
set -euo pipefail
REPO=/home/ltc/flyagle/eskf_localizer
OUT=/media/ltc/新加卷/autoeagle/phase_nm8b_short_prediction_2026-12-12/build/source_independent_align
mkdir -p "$(dirname "$OUT")"
g++ -std=c++17 -O2 \
  -I/home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include \
  $(pkg-config --cflags pcl_common pcl_io pcl_filters) \
  "$REPO/research/adaptive_ndt_20261210/nm8b/source_independent_align.cpp" \
  -L/home/ltc/flyagle/auto-eagle/install/ndt_omp/lib \
  -Wl,-rpath,/home/ltc/flyagle/auto-eagle/install/ndt_omp/lib \
  -lndt_omp $(pkg-config --libs pcl_common pcl_io pcl_filters) \
  -o "$OUT"
printf '%s\n' "$OUT"
