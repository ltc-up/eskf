# eskf_localizer

15D ROS2 ESKF for A2RL localization. This package lives in
`auto-eagle/src/a2rl_localization/eskf_localizer` on `eskf_test`. The research
worktree remains a backup and is not required to build or run the package.
The original `ekf_localizer`, `ekf_converter`, CUDA-NDT, fusion undistortion,
`global_init` and `base_observer` sources are unchanged by this package.

## Build and isolated launch

From the `auto-eagle` root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select eskf_localizer --symlink-install
source install/setup.bash
ros2 launch eskf_localizer eskf_test.launch.py
```

`--packages-up-to eskf_localizer` builds missing workspace dependencies if
needed. The launch accepts `config_file`, `namespace` (default `eskf_test`) and
`use_sim_time` (default `true`). The default namespace keeps test Odometry
separate from production. `config/eskf_localizer.yaml` is the general
configuration. `config/loop44_0105_eskf.yaml` retains the I2 replay settings:
LiDAR and Kistler on, continuous GNSS and Wheel fallback off, VectorNav IMU
fallback off. To use production absolute output names, supply that replay YAML
and an isolated ROS domain with the old EKF/converter stopped. The ESKF never
broadcasts dynamic `map -> base_link`; `base_observer` owns that TF.

## Architecture

- `core/`: Eigen-only state `[p,v,R,bg,ba]`, right perturbation
  `[dp,dv,dtheta,dbg,dba]`, midpoint IMU propagation, full 15×15 covariance,
  Joseph update, SO(3) reset, 500 ms delayed replay and historical query.
- `measurements/`: independent 6D LiDAR, 3D GNSS, Kistler vx/vy and Wheel vx
  residuals, Jacobians, covariance and gates.
- `adapters/`: ROS message conversion, multi-source IMU selection, raw velocity
  validation, TF/YAML extrinsics and compatible ROS output.
- `manager/`: initialization, runtime sensor modes and source-specific health.
- `eskf_node`: subscriptions, services, event scheduling and publication.

The Phase I3 refactor does not alter core state order, propagation/Joseph/reset
formulas, noise, LiDAR R/gates or G2 velocity observation variance. A non-IMU
observation that arrives before the IMU history needed for its Header time is
held and retried after later IMU samples; the same observation is counted at
most once. The core rejects propagation intervals above 25 ms rather than
inventing missing IMU data. During a complete outage the node reports
degraded/lost tracking; it never refreshes a stale pose by changing its time.

## Sensor inputs

| Parameter | Default topic | Type / meaning |
|---|---|---|
| `topics.bosch_imu` | `/sensor/bosch/imu` | `sensor_msgs/Imu`, primary 200 Hz inertial input |
| `topics.vectornav_imu` | `/vectornav/raw/imu` | `vectornav_msgs/ImuGroup`, optional backup at its native rate |
| `topics.kistler` | `/sensor/kistler/measurement` | `eav25_bsu_msgs/Kistler`, raw `velocity_raw.x/y` |
| `topics.kistler_status` | `/sensor/kistler/status` | `KistlerStatus`, `stst=0` usable |
| `topics.wheel` | `/vehicle/eav26_bsu/wheels_speed` | `WheelSpeed`, raw left/right angular speed |
| `topics.steering` | `/vehicle/eav26_bsu/psa_status` | `PsaStatus`, steering angle |
| `topics.lidar_pose` | `/localization/ndt_pose` | `PoseWithCovarianceStamped`, map/base pose |
| `topics.initial_pose` | `/initialpose3d` | transient-local map/base initial pose from `global_init` |
| `topics.gnss` | `/vectornav/raw/gps` | optional continuous 3D GNSS; disabled by default |
| `topics.planner_s` | `/flyeagle/a2rl/planner/reference_s_distance` | AUTO GNSS road-section input |

All topics can be set in YAML or remapped. Original Header timestamps, rather
than callback arrival times, determine fusion order. Bosch's subscription
keeps depth 200. Bosch and VectorNav measurements are rotated into base axes
using cached static extrinsics. `ImuInputManager` prioritizes Bosch, uses a
50 ms timeout for an enabled VectorNav backup, and estimates the inter-sensor
rate/force offset from overlapping samples before handoff. Independent causal
FIR coefficients default to `[1.0]`; the ESKF's `bg/ba` are applied once in
core. A custom FIR changes timing/noise behavior and requires separate
validation. The production converter's 100 Hz combined Twist and low-pass
acceleration are not treated as a 200 Hz inertial stream.

The `VelocityAdapter` requires finite Kistler fields, a unique Header stamp,
recent `stst=0`, and rejects the production zero-resultant fault when a recent
Wheel speed is above 5 m/s. Selection is mutually exclusive for longitudinal
Kistler/Wheel speed in a 100 ms window; Kistler lateral speed remains separate.
The raw G2 Kistler variance is 0.26 (m/s)^2. The old converter's 0.01 or 50
covariance, filtered/extrapolated 100 Hz Twist, and gap-to-zero behavior are
comparison semantics, not ESKF observations. See
`test/loop44_velocity_audit.md` for loop44's EAV25 raw-wheel and historical
standardized-Twist interfaces; the current EAV26 raw-wheel contract is separate.

## Outputs and controls

| Parameter / service | Default relative name | Type |
|---|---|---|
| `topics.odom` | `localization/pose_twist_fusion_filter/kinematic_state` | `nav_msgs/Odometry`, map/base_link |
| `topics.pose_prediction` | `localization/deskew/pose` | `PoseStamped`, Header-time prediction |
| `topics.twist_compat` | `localization/twist_estimator/twist_from_ins` | `TwistWithCovarianceStamped`, selected sensor motion |
| `topics.acc_compat` | `localization/acc_lowpass` | `Vector3Stamped`, transformed specific force |
| `state`, `diagnostics` | node namespace | tracking state, source counts/reasons/ages |
| `trigger_node` | node namespace | `std_srvs/SetBool` |
| `set_sensor_modes` | node namespace | `eskf_localizer/SetSensorModes` |
| `get_historical_pose` | node namespace | `eskf_localizer/GetHistoricalPose` |
| `relocalize` | node namespace | `eskf_localizer/Relocalize` |

Mode parameters: `use_lidar_pose=true`, `use_gnss=0` (off; 1 on; 2 AUTO),
`use_kistler=true`, `use_wheel_fallback=true` and
`use_vectornav_fallback=true` in the general config. The I2 replay config
explicitly disables both fallbacks to preserve its baseline. `global_init`
may still use VectorNav GNSS for its initial pose when continuous ESKF GNSS is
off. The service and dynamic ROS parameters update sensor modes without
changing the core state. Diagnostics distinguish unavailable IMU/velocity,
rejected observations and overall TRACKING/DEGRADED/LOST.

Static `base_link <- sensor` extrinsics come from TF2 when available, with
explicit seven-element `[x,y,z,qx,qy,qz,qw]` YAML fallbacks. They are checked
and cached at startup; TF/YAML conflicts are reported. Odometry pose, body
velocity and 6×6 covariance include the IMU-to-base lever correction.

## Validation status

The I2 reference run is recorded at
`auto-eagle/build/phase_i2_loop44_0105/runs/manual_window_cuda_ndt_qos200_20261120/REPORT.md`:
917.804 s full raw-bag replay, 18,270 CUDA-NDT frames, 18,212 accepted LiDAR
updates and 183,016 accepted IMU updates. It used the I2 source/configuration,
not this Phase I3 refactor. During Phase I3, the migrated package built in the
host workspace and its 40 unit tests plus `smoke_node.py`/`smoke_tf.py` passed
before the user narrowed this round to compilation only. The brief I3 replay
attempt initialized successfully but loaded a stale compile-time NDT map path;
no I3 closed-loop result is claimed. The isolated test session was stopped.

There is no independent trajectory ground truth, validated dual-IMU outage
recovery, loop44 EAV25 Wheel input fused by this ESKF version, or hardware
acceptance result from that run. The bag itself contains EAV25 raw-wheel and
historical standardized-Twist records; see `test/loop44_velocity_audit.md`.

## Operator-initiated static relocalization

The first valid `/initialpose3d` initializes the ESKF automatically. If the
operator sees a bad match, keep the vehicle stopped and press Enter at
global_init's existing `ENTER = auto retry` prompt. A new successful
`/initialpose3d` result starts a new ESKF epoch automatically; no pose entry or
timestamp alignment is required. The ESKF checks the new result Header, the
matching successful global_init scan Header, and continuous low-motion evidence
from the same mutually-exclusive Kistler/Wheel `vx` selection used during
fusion. A fresh valid Kistler `vy` adds a lateral-motion veto. Missing or
invalid speed is never substituted with zero. Loop44 EAV25 uses the existing
`wheel_velocity` conversion only when the ESKF has also received a fresh raw
EAV25 wheel packet with matching source time. Fresh selected speed and IMU
Headers must remain within 100 ms, without requiring 25 ms pose/IMU alignment.
The original pose Header is retained for freshness and duplicate checks, while
the new epoch time comes from a fresh selected real IMU sample.
In motion, recovery uses valid IMU sources and local NDT observations;
otherwise tracking is reported as DEGRADED/LOST. The explicit `/relocalize`
service remains available for existing static clients and applies the same checks.
