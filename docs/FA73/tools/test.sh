set -eo pipefail
source "$(dirname "$0")/env.sh"
D=$PWD
B=$(sed -n 's/^build=//p' build.log)/eskf_localizer
cd "$B"
flags=$(sed -n 's/^CXX_.* = //p' CMakeFiles/eskf_node.dir/flags.make|tr '\n' ' ')
eval "g++ $flags -O0 -c $HOME/flyagle/eskf_localizer/test/test_fa73.cpp -o $D/test.o"
sed "s|CMakeFiles/eskf_node.dir/src/main.cpp.o -o eskf_node |$D/test.o $D/replay_publish.o -lgtest_main -lgtest -o $D/test73 |" CMakeFiles/eskf_node.dir/link.txt | bash -e
printf '1010000000 1040000000\n1060000000 1080000000\n' > "$D/unit.txt"
FA73_INTERVALS="$D/unit.txt" "$D/test73"
