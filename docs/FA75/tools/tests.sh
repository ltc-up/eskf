set -eo pipefail
D=$PWD
source /opt/ros/jazzy/setup.bash
source ../../../eskf_build/install/messages/local_setup.bash
P=$(sed -n 's/^install=//p' v2.log|head -1)
source "$P/local_setup.bash"
T=$D/../../../eskf_build/fa75_$(basename "$D")_release
cmake -S ~/flyagle/eskf_localizer -B "$T" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON > config.log 2>&1
cmake --build "$T" -j3 > testbuild.log 2>&1
export LD_LIBRARY_PATH="$T:$LD_LIBRARY_PATH"
ctest --test-dir "$T" --output-on-failure >ctest.log 2>&1
