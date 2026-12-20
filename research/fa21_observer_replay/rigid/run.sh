set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/flyagle/auto-eagle-main/install/local_setup.bash"
export ROS_DOMAIN_ID=201 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOG_DIR="$PWD/log"
"$HOME/flyagle/auto-eagle-main/build/base_observer/base_observer_node" --ros-args -p single_odometry:=true -p use_ekf:=true -p use_sim_time:=true >node.log 2>&1 &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
python3 smoke.py "$1"
