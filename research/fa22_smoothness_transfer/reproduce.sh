#!/usr/bin/env bash
set -eo pipefail
# Usage: bash reproduce.sh /path/to/empty/output [original-loop7.mcap]
BASE=$(cd "$(dirname "$0")" && pwd)
E=$(dirname "$BASE")
D=$1; mkdir "$D"; cd "$D"
export OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg MPLCONFIGDIR="$PWD/.mpl"
source /opt/ros/jazzy/setup.bash
source "$HOME/flyagle/auto-eagle-main/install/local_setup.bash"
P="$E/fa19_ePBRxfJm"; F="$E/fa20_98GjKQGV"
sha256sum -c "$P/binaries.sha256"
cp "$BASE"/{cross.py,loop7.py,frozen.cpp,frozen_score.py,study.cpp,shock.cpp,score.py} .
/usr/bin/python3 cross.py "$E"
/usr/bin/python3 loop7.py "$E"/loop7_eav25_gps_cold_20261219.deEAnJ "${2:-/media/ltc/T7/loop7_loc/loop7_loc_0.mcap}" "$F"
S="$HOME/flyagle/eskf_localizer/src"; K="$HOME/flyagle/auto-eagle-main/build/eskf_localizer/libeskf_core.a"
for n in frozen shock; do g++ -std=c++17 -O3 -DNDEBUG -I"$S/internal" -I/usr/include/eigen3 "$n.cpp" "$K" -o "$n"; done
./frozen "$E/fa21_9qGddTGZ/replay/events.in" | tee frozen.log
./shock | tee shock.log
/usr/bin/python3 frozen_score.py "$F"
cp "$P/windows.json" .
ln -s "$P"/*.A "$P"/*.imu "$P"/*.lever "$P"/*.C20 .
bash "$P/build.sh"
for w in w550 w660 w809 w858 w930 w1217 L44lap0 L44lap4; do ./study "$w" D20 20; done
/usr/bin/python3 score.py
