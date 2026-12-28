export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
source /opt/ros/jazzy/setup.bash
source ~/flyagle/auto-eagle/install/local_setup.bash
P=$(sed -n 's/^install=//p' "$1"|head -1)
source "$P/local_setup.bash"
