# eskf_localizer

15D ROS2 ESKF for A2RL localization. Production runs it in the root namespace
as the replacement localization estimator. Research and smoke launches remain
available under `/eskf_test`.

## Build and launch

From the `auto-eagle` root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select eskf_localizer --symlink-install
source install/setup.bash
ros2 launch eskf_localizer eskf_localizer.launch.py
```

`--packages-up-to eskf_localizer` builds missing workspace dependencies if
needed. The production launch defaults to the root namespace and
`use_sim_time=false`; `eskf_test.launch.py` remains namespaced for isolated smoke tests. The formal
configuration enables Kistler, Wheel fallback and VectorNav IMU fallback. The
Loop44 research YAML is kept separate. Stop the old EKF before production
activation. The ESKF never broadcasts dynamic `map -> base_link`;
`base_observer` owns that TF.

## Architecture

- `core/`: Eigen-only state `[p,v,R,bg,ba]`, right perturbation
  `[dp,dv,dtheta,dbg,dba]`, midpoint IMU propagation, full 15×15 covariance,
  Joseph update, SO(3) reset, 500 ms delayed replay and historical query.
- `measurements/`: independent 6D LiDAR, 3D GNSS, Kistler vx/vy and Wheel vx
  residuals, Jacobians, covariance and gates.
- `adapters/`: ROS message conversion, multi-source IMU selection, raw velocity
  validation, TF/YAML extrinsics and compatible ROS output.
- `manager/`: initialization, runtime sensor modes, source event health and a lightweight receive watchdog.
- `eskf_node`: subscriptions, services, event scheduling and publication.

The Phase I3 refactor does not alter core state order, propagation/Joseph/reset
formulas, noise, LiDAR R/gates or G2 velocity observation variance. A non-IMU
observation that arrives before the IMU history needed for its Header time is
held and retried after later IMU samples; the same observation is counted at
most once. The core rejects propagation intervals above 25 ms rather than
inventing missing IMU data. During a complete outage the node reports
degraded/lost tracking; it never refreshes a stale pose by changing its time.
Receive age uses a monotonic clock at the subscription boundary; Header
freshness remains on sensor/ROS time, while content validity, fusion acceptance
and compute-queue wait are reported independently. During an intentional rosbag
pause, receive diagnostics will age into `RECEIVE_TIMEOUT` on wall time even
though `/clock` and Header-based filter health remain paused. This receive
watchdog is diagnostic only and does not change source arbitration, estimator
health or scheduling. After
formal activation, failure to accept the first enabled position observation
changes state to DEGRADED after 1 s and LOST after 3 s. Before activation,
manual initialization may wait without a timeout. A later accepted position
observation recovers through the existing health logic.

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

| Parameter / service | Production name | Type |
|---|---|---|
| `topics.odom` | `localization/pose_twist_fusion_filter/kinematic_state` | `nav_msgs/Odometry`, map/base_link |
| `topics.pose_prediction` | `/localization/eskf/prediction` | `PoseStamped`, initialized ESKF prediction for Foxglove; separate from Deskew and not consumed by production nodes |
| `topics.twist_compat` | `localization/twist_estimator/twist_from_ins` | `TwistWithCovarianceStamped`, selected sensor motion |
| `topics.acc_compat` | `localization/acc_lowpass` | `Vector3Stamped`, transformed specific force |
| `/eskf_state`, `/diagnostics` | root namespace | init/tracking state; source and publication diagnostics |
| `trigger_node` | `/trigger_node` | `std_srvs/SetBool` |
| `set_sensor_modes` | `/set_sensor_modes` | `eskf_localizer/SetSensorModes` |
| `get_historical_pose` | `/get_historical_pose` | `eskf_localizer/GetHistoricalPose` |
| `relocalize` | `/relocalize` | `eskf_localizer/Relocalize` |

The `set_sensor_modes` request contains only `use_lidar_pose` and `use_gnss`
(0 off, 1 on, 2 AUTO). Kistler/Wheel and Bosch/VectorNav source selection stays
in YAML and is resolved by existing validity and arbitration logic. Production
defaults enable Kistler, Wheel fallback and VectorNav fallback. `global_init`
may still use VectorNav GNSS for its initial pose when continuous ESKF GNSS is
off. The service and dynamic ROS parameters update sensor modes without
changing the core state. Diagnostics distinguish unavailable IMU/velocity,
rejected observations and overall TRACKING/DEGRADED/LOST.

The legacy converter must be stopped when ESKF is the selected estimator. Its
`filter_inited` parameter does not gate the Twist/acceleration publishers, so
setting it false does not prevent duplicate compatibility messages.
`mode_eskf_ndt.sh` is a sequential operator script. Run it after `global_init`
succeeds and the operator accepts the initial match. It checks bounded service
replies, unique formal Odometry/Twist/Acc publishers and the NDT Seed
subscription; the trigger service validates initialization. It opens formal
ESKF output so NDT can consume a fresh Odometry Seed; only after an NDT pose is
accepted and ESKF reports TRACKING does it switch the Observer and stop
initialization helpers. A failure before Observer handoff disables formal
output; after handoff starts, the script leaves ESKF output on if the result is
ambiguous. It checks the parameter service response and prints key OK/ERROR
steps and final `/eskf_state`. Inspect per-source receive age, Header age,
content/fusion result, source selection and health in Foxglove. Research matrix and per-event traces
are opt-in via `I6_TRACE_STATE`, `I6_TRACE_GNSS` and `I6_TRACE_LIDAR`; production
leaves them disabled. The independent prediction remains available after
initialization; formal Odometry, Twist and acceleration remain trigger-gated.

Static `base_link <- sensor` extrinsics come from TF2 when available, with
explicit seven-element `[x,y,z,qx,qy,qz,qw]` YAML fallbacks. They are checked
and cached at startup; TF/YAML conflicts are reported. Odometry pose, body
velocity and 6×6 covariance include the IMU-to-base lever correction.

## Validation status

The current Release build and all 26 Core/Adapter unit tests passed. A 60 s
Loop44 raw-bag test in ROS Domain 1 completed global initialization, activated
from `INITIALIZED`, accepted NDT updates, reached `TRACKING`, switched
`/base_observer_node`, and stopped `global_init`. It fused 1,054 LiDAR updates
with zero rejects; Bosch Header intervals were about 5.6–6.1 ms, input queue
wait about 1.0 ms and maximum Replay time 0.39 ms.
After the final script changes, a real 38.5 s replay from the Loop44 start
completed the script, switched the Observer, printed TRACKING and remained
TRACKING for another 5 s. Logs are under `/tmp/i5_script_final/`.

The final 917.804 s Loop44 run used Release binaries, Domain 1,
`rmw_cyclonedds_cpp`, 1× playback and `map_0105_voxel_fix.pcd`. It ended in
`TRACKING`, with 18,162 LiDAR updates accepted, 36 rejected, zero deferred
events, zero stale Seeds, and no LOST state. There were 44 brief
DEGRADED→TRACKING recoveries (longest 0.8 s); a short physical/NIS rejection
episode accounted for most rejects, so this is not a rejection-free run.
Across 880 one-second diagnostics windows, no input or queue drops were
reported; maximum receive gap was 27.45 ms, queue wait 1.85 ms, queue peak 21,
and Replay 3.16 ms. This verifies engineering stability and bounded recovery,
not a localization-accuracy improvement. The final receive-watchdog reporting
cleanup after the run changes only one-shot diagnostic entries, not estimator
processing. Full configuration hashes and logs are in
`research/i5_final_cleanup/I5_FINAL_ENGINEERING_REPORT.md`.

The smoke test also exercised pre-initialization activation rejection,
delayed activation, first-position timeout and recovery, invalid IMU-frame
reporting, LiDAR receive timeout and recovery, velocity outage and recovery.
Bosch/VectorNav arbitration and recovery remain covered by the Adapter tests;
the synthetic ROS smoke does not claim a calibrated dual-IMU hardware handoff.
The activation script's NDT-pose timeout was also injected: it exited nonzero
and disabled formal output through `/trigger_node`.

There is no independent trajectory ground truth, validated dual-IMU outage
recovery, loop44 EAV25 Wheel input fused by this ESKF version, or hardware
acceptance result from that run. The bag itself contains EAV25 raw-wheel and
historical standardized-Twist records; see `test/loop44_velocity_audit.md`.

## Operator-initiated static relocalization

The first valid `/initialpose3d` initializes the ESKF automatically, but formal
Odometry and compatibility outputs stay gated until `/trigger_node` succeeds. If the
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


## Production operation

Build the formal package in the existing workspace and launch the root-namespace
ESKF (and the production AHRS as specified by the launch):

```bash
cd /home/ltc/flyagle/auto-eagle
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to eskf_localizer --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch eskf_localizer eskf_localizer.launch.py
```

Run `bash script/mode_eskf_ndt.sh` after global initialization and an operator
has confirmed the initial match; it activates ESKF output to bootstrap the
first NDT Seed, then waits for TRACKING. The script sets
the AHRS heading reference and LiDAR/GNSS mode, then requires healthy
`INITIALIZED` or `TRACKING` state, fresh IMU/selected velocity, finite filter
state, sole ESKF output ownership, sole Deskew pose ownership and an NDT Seed
subscriber. It opens formal output to bootstrap the NDT Seed loop, waits a bounded interval for an accepted
NDT pose and `TRACKING`, then switches the discovered Observer node to ESKF
and stops `ndt_init_guess` and `global_init`. If the NDT loop does not close,
the script disables formal output and reports failure. It does not require the
first NDT observation before activation.
Do not run the replaced converter alongside ESKF: it publishes the observer
Twist/acceleration topics, and `filter_inited` does not suppress those outputs.

`/eskf_state` reports `UNINITIALIZED`, `INITIALIZED`, `TRACKING`, `DEGRADED`
or `LOST`; `/diagnostics` additionally reports `initialized`,
`publication_active`, accepted/rejected counts, processed-event Header age and
last-good Header age. Per-source receive age uses a monotonic clock and is
separate from event Header age. `IMU_CALLBACK_DIAG` reports receive gaps, queue
wait, dropped inputs and Replay timing.
Initialization and filtering continue while publication is inactive. The
`trigger_node` activation request is rejected until initialized, position
observations and IMU/selected velocity are healthy.

The four ESKF business services are:

- `ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes "{use_lidar_pose: true, use_gnss: 0}"` — select LiDAR pose and GNSS OFF/ON/AUTO.
- `ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}"` — activate formal publication after TRACKING; `false` disables publication while filtering continues.
- `ros2 service call /get_historical_pose eskf_localizer/srv/GetHistoricalPose "{stamp: {sec: 0, nanosec: 0}}"` — query a retained historical state at a Header time.
- `ros2 service call /relocalize eskf_localizer/srv/Relocalize "{pose: {header: {stamp: {sec: 0, nanosec: 0}, frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}, stationary_confirmed: true}"` — static, operator-confirmed reinitialization from a fresh global_init result. Missing speed is not static evidence.

Typical startup order is sensors and `/clock` (when replaying), ESKF/AHRS,
`global_init`, NDT/Deskew, wait for a valid initial pose and inspect the match,
then run the activation script to bootstrap NDT and establish tracking. For a stationary correction, keep the vehicle stopped,
run `global_init` again, verify its fresh result, then call `/relocalize` with
that result and `stationary_confirmed: true`. The old transient-local pose is
not accepted as a new relocation.
