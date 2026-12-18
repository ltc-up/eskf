# ESKF Localizer

ROS 2 Jazzy 15D ESKF for vehicle integration. The standard LiDAR input is
`geometry_msgs/msg/PoseWithCovarianceStamped` on `/localization/ndt_pose`.
The node uses scan Header time for LiDAR updates and preserves the
initialization, delayed replay, Kistler/Wheel arbitration and Seed/odometry
outputs from the real-vehicle research baseline.

## Build and integration

Build in the existing ESKF overlay:
`bash '/media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace' build`.
Run the overlay's `verify` command before using it. The generic launch file is
`launch/eskf_localizer.launch.py`; verify the effective TF, sensor topics,
QoS, clock, initialization and output activation for the vehicle before use.
The default YAML is an integration template with the existing vehicle TF
fallbacks; do not use these values for a different vehicle or for simulation
without independently qualifying them.

This branch is for integration and shadow operation, not approval to replace
the production EKF. Dataset-specific configs, replay runners, reports and
results live on `codex/fa8-spatial-bias-limit` and the external `eskf_data`
volume. Research overlays need their own exact-commit builds.
