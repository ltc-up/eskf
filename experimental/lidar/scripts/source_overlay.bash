# Source this file; it prepares paths only, never launches a node or bag.
_i10_archive=${I10_ARCHIVE:-/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p1_gicp_residual_2026-12-05}
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
export AMENT_PREFIX_PATH="$_i10_archive/install/frontend_gicp:$_i10_archive/install/eskf:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$_i10_archive/install/frontend_gicp/lib:$_i10_archive/install/lidar/lib:$_i10_archive/install/eskf/lib:$_i10_archive/install/param_management_cpp/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$_i10_archive/install/eskf/lib/python3.12/site-packages:${PYTHONPATH:-}"
unset _i10_archive
