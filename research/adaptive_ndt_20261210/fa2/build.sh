#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then echo "usage: build.sh <external-build-dir>" >&2; exit 2; fi
build_dir=$1
mkdir -p "$build_dir"
repo_root=$(cd "$(dirname "$0")/../../.." && pwd)
ndt_prefix=/home/ltc/flyagle/auto-eagle/install/ndt_omp
g++ -O2 -std=c++17 -fopenmp \
  -I"$ndt_prefix/include/ndt_omp" \
  $(pkg-config --cflags pcl_io pcl_registration) \
  "$repo_root/research/adaptive_ndt_20261210/fa2/uncertainty/native_ndt_probe.cpp" \
  -L"$ndt_prefix/lib" -Wl,-rpath,"$ndt_prefix/lib" -lndt_omp \
  $(pkg-config --libs pcl_io pcl_registration) \
  -o "$build_dir/native_ndt_probe"
g++ -O2 -std=c++17 -fopenmp \
  $(pkg-config --cflags pcl_io) \
  "$repo_root/research/adaptive_ndt_20261210/fa2/uncertainty/filter_source_pcd.cpp" \
  $(pkg-config --libs pcl_io) \
  -o "$build_dir/filter_source_pcd"
sha256sum "$build_dir/native_ndt_probe" "$build_dir/filter_source_pcd"
