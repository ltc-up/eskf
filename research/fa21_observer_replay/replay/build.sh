set -e
s=$HOME/flyagle/eskf_localizer
sed '/^    if (i == index) {/i\    auditStep(events_[i],s.estimate,s.held,step_update);' "$s/src/estimation/delayed_replay.cpp" > replay.inc
g++ -O3 -DNDEBUG -std=c++17 -I "$s/src/internal" -I/usr/include/eigen3 native.cpp "$HOME/flyagle/auto-eagle-main/build/eskf_localizer/libeskf_core.a" -o native
