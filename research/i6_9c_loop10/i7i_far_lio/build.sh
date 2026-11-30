#!/usr/bin/env bash
set -euo pipefail

# Build the unmodified, commit-pinned upstream C++ library and this isolated
# adapter.  All generated files stay outside the source checkout.
FAR_SOURCE_DIR="${FAR_SOURCE_DIR:-/home/ltc/flyagle/3rd_party/FAR-LIO}"
I7I_BUILD_DIR="${I7I_BUILD_DIR:-/tmp/i7i_far_repro}"
if [[ ! -d "$FAR_SOURCE_DIR/.git" ]]; then
  git clone --recurse-submodules https://github.com/TUMFTM/FAR-LIO.git "$FAR_SOURCE_DIR"
  git -C "$FAR_SOURCE_DIR" checkout ef20510316ad1f8dbf2e428e4a193f700493eccd
  git -C "$FAR_SOURCE_DIR" submodule update --init --recursive
fi
test "$(git -C "$FAR_SOURCE_DIR" rev-parse HEAD)" = ef20510316ad1f8dbf2e428e4a193f700493eccd
test "$(git -C "$FAR_SOURCE_DIR/submodules/TAM__common" rev-parse HEAD)" = 4b19b608bdd8b6d6c60747e3fcfa1288399c3186

source /opt/ros/jazzy/setup.bash
colcon --log-base "$I7I_BUILD_DIR/upstream_log" build \
  --base-paths "$FAR_SOURCE_DIR/lib_cpp/state_estimation_cpp" "$FAR_SOURCE_DIR/submodules/TAM__common" \
  --packages-up-to tam_state_estimation --build-base "$I7I_BUILD_DIR/upstream_build" \
  --install-base "$I7I_BUILD_DIR/upstream_install" --parallel-workers 4 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source "$I7I_BUILD_DIR/upstream_install/setup.bash"
colcon --log-base "$I7I_BUILD_DIR/adapter_log" build \
  --base-paths "$(dirname "$0")" --packages-select i7i_far_lio_replay \
  --build-base "$I7I_BUILD_DIR/adapter_build" --install-base "$I7I_BUILD_DIR/adapter_install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
printf '%s\n' "$I7I_BUILD_DIR/adapter_build/i7i_far_lio_replay/i7i_far_lio_replay"
