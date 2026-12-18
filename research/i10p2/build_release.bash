#!/usr/bin/env bash
# This script builds and runs synthetic unit tests only. It never reads a bag/PCD or launches ROS nodes.
set -euo pipefail
I10_ARCHIVE=${I10_ARCHIVE:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05}
I10_SOURCE=${I10_SOURCE:-/home/ltc/flyagle/eskf_localizer}
I10_LINK=${I10_LINK:-/tmp/i10p2_archive}
if [[ -e "$I10_LINK" || -L "$I10_LINK" ]]; then
  [[ $(readlink -f "$I10_LINK") == $(readlink -f "$I10_ARCHIVE") ]] || { echo "archive alias points elsewhere" >&2; exit 1; }
else
  ln -s "$I10_ARCHIVE" "$I10_LINK"
fi
set +u # ROS underlay setup references optional unset variables
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
set -u
mkdir -p "$I10_LINK"/{build,install,logs}
for dep in param_management_cpp tsl_logger_cpp; do
  if [[ $dep == param_management_cpp ]]; then
    dep_src="$I10_LINK/references/dependencies/parameter_management/TAM__param_management-66c1481b16d9a86497751f91b0d048ad8d129921/$dep"
  else
    dep_src="$I10_LINK/references/dependencies/time_series_logging/tsl-d91a26211bdba041e3e1d329755f2e5697b1db0a/$dep"
  fi
  cmake -S "$dep_src" -B "$I10_LINK/build/$dep" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$I10_LINK/install/$dep" > "$I10_LINK/logs/${dep}_configure.log" 2>&1
  cmake --build "$I10_LINK/build/$dep" -j4 > "$I10_LINK/logs/${dep}_build.log" 2>&1
  cmake --install "$I10_LINK/build/$dep" > "$I10_LINK/logs/${dep}_install.log" 2>&1
done
cmake -S "$I10_SOURCE" -B "$I10_LINK/build/eskf" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DBUILD_LIDAR_EXPERIMENTS=OFF -DCMAKE_INSTALL_PREFIX="$I10_LINK/install/eskf" > "$I10_LINK/logs/eskf_configure.log" 2>&1
cmake --build "$I10_LINK/build/eskf" -j4 > "$I10_LINK/logs/eskf_build.log" 2>&1
ctest --test-dir "$I10_LINK/build/eskf" --output-on-failure > "$I10_LINK/logs/eskf_test.log" 2>&1
cmake --install "$I10_LINK/build/eskf" > "$I10_LINK/logs/eskf_install.log" 2>&1
nvidia-smi > "$I10_LINK/logs/nvidia_preflight.log"
cmake -S "$I10_SOURCE/experimental/lidar" -B "$I10_LINK/build/lidar"   -DCMAKE_BUILD_TYPE=Release -DESKF_LIDAR_FAR_CUDA=ON -DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc -DCMAKE_CUDA_ARCHITECTURES=120   -DSMALL_GICP_ROOT="$I10_LINK/references/small_gicp" -DFAR_LIO_ROOT="$I10_LINK/references/FAR-LIO" -DFAR_DEPS_ROOT="$I10_LINK/references/dependencies"   -Dparam_management_cpp_DIR="$I10_LINK/install/param_management_cpp/share/param_management_cpp/cmake"   -Dtsl_logger_cpp_DIR="$I10_LINK/install/tsl_logger_cpp/share/tsl_logger_cpp/cmake"   -DCMAKE_INSTALL_PREFIX="$I10_LINK/install/lidar" > "$I10_LINK/logs/lidar_configure.log" 2>&1
cmake --build "$I10_LINK/build/lidar" -j4 > "$I10_LINK/logs/lidar_build.log" 2>&1
ctest --test-dir "$I10_LINK/build/lidar" --output-on-failure > "$I10_LINK/logs/lidar_test.log" 2>&1
cmake --install "$I10_LINK/build/lidar" > "$I10_LINK/logs/lidar_install.log" 2>&1
for mode in gicp default; do
  enabled=OFF; [[ $mode == gicp ]] && enabled=ON
  cmake -S "$I10_SOURCE/experimental/lidar_ros" -B "$I10_LINK/build/frontend_$mode" -DCMAKE_BUILD_TYPE=Release     -DBUILD_TESTING=ON -DBUILD_NDT_TESTS=ON -DBUILD_GICP_EXPERIMENTS="$enabled"     -Deskf_lidar_experimental_DIR="$I10_LINK/install/lidar/lib/cmake/eskf_lidar_experimental"     -Deskf_localizer_DIR="$I10_LINK/install/eskf/share/eskf_localizer/cmake"     -DCMAKE_INSTALL_PREFIX="$I10_LINK/install/frontend_$mode" > "$I10_LINK/logs/frontend_${mode}_configure.log" 2>&1
  cmake --build "$I10_LINK/build/frontend_$mode" -j3 > "$I10_LINK/logs/frontend_${mode}_build.log" 2>&1
  ctest --test-dir "$I10_LINK/build/frontend_$mode" --output-on-failure > "$I10_LINK/logs/frontend_${mode}_test.log" 2>&1
  cmake --install "$I10_LINK/build/frontend_$mode" > "$I10_LINK/logs/frontend_${mode}_install.log" 2>&1
done
cmake -S "$I10_SOURCE/experimental/lidar" -B "$I10_LINK/build/lidar_cpu" -DCMAKE_BUILD_TYPE=Release \
  -DESKF_LIDAR_FAR_CUDA=OFF -DSMALL_GICP_ROOT="$I10_LINK/references/small_gicp" \
  -DCMAKE_INSTALL_PREFIX="$I10_LINK/install/lidar_cpu" > "$I10_LINK/logs/lidar_cpu_configure.log" 2>&1
cmake --build "$I10_LINK/build/lidar_cpu" -j3 > "$I10_LINK/logs/lidar_cpu_build.log" 2>&1
ctest --test-dir "$I10_LINK/build/lidar_cpu" --output-on-failure > "$I10_LINK/logs/lidar_cpu_test.log" 2>&1
if [[ -x /usr/local/cuda/bin/compute-sanitizer ]]; then
  /usr/local/cuda/bin/compute-sanitizer --tool memcheck --leak-check full --error-exitcode 91 \
    "$I10_LINK/build/lidar/test_lidar_experimental" \
    --gtest_filter='Registration.FarCudaRigidAndLifecycle:Registration.CudaResourceLifetime' \
    > "$I10_LINK/logs/cuda_memcheck.log" 2>&1
fi
