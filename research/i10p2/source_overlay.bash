#!/usr/bin/env bash
# Prepare ROS paths only. This file never starts a node or bag player.
I10P2_ROOT=${I10P2_ROOT:-/home/ltc/flyagle/eskf_localizer}
I10P2_ARCHIVE=${I10P2_ARCHIVE:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05}
set +u
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source "$I10P2_ARCHIVE/install/eskf/share/eskf_localizer/local_setup.bash"
source "$I10P2_ARCHIVE/install/frontend_gicp/share/lidar_ndt/local_setup.bash"
set -u
export LD_LIBRARY_PATH="$I10P2_ARCHIVE/install/frontend_gicp/lib:$I10P2_ARCHIVE/install/lidar/lib:$I10P2_ARCHIVE/install/eskf/lib:$I10P2_ARCHIVE/install/param_management_cpp/lib:$I10P2_ARCHIVE/install/tsl_logger_cpp/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$I10P2_ARCHIVE/install/eskf/lib/python3.12/site-packages:${PYTHONPATH:-}"
