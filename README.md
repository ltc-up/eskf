# eskf_localizer

15D ROS2 ESKF for A2RL localization. Production runs it in the root namespace
as the replacement localization estimator. Research and smoke launches remain
available under `/eskf_test`.

## Build and launch

From the `auto-eagle` root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select eskf_localizer --cmake-args -DCMAKE_BUILD_TYPE=Release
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

- `kalman_filter/`: Eigen-only 15D state, IMU propagation, covariance and Joseph update.
- `measurements/`: LiDAR, GNSS, Kistler and Wheel residuals, covariances and gates.
- `delayed_replay`: Header-time event ordering, retained history, delayed updates and atomic replay.
- `adapters/`: ROS message conversion, static extrinsics, validation and compatible ROS output.
- `manager/imu_input_manager`: Bosch primary / VectorNav backup selection, causal FIR and overlap calibration.
- `manager/velocity_input_manager`: sensor-time Kistler/Wheel vx arbitration and independent Kistler vy selection; only Replay decides actual fusion.
- `manager/state_machine`: the single receive, Header freshness, activation, clock pause, source and aggregate health decision point.
- `manager/initialization_manager` and `sensor_mode_manager`: initial pose lifecycle and runtime sensor modes.
- `state_estimator`: owns all non-ROS managers and the sole Replay instance; initializes, relocates, selects IMU and velocity inputs, commits Header-time events, retries deferred updates and provides consistent state snapshots.
- `diagnostics`: reads those snapshots, publishes `/eskf_state` and `/diagnostics`, and prints two color-coded one-second summaries after the filter lock is released.
- `eskf_node`: ROS parameters, subscriptions, services, bounded receive/compute queue, message adapters and compatible outputs.

The ESKF state order, propagation/Joseph/reset formulas, noise, LiDAR R/gates,
velocity observation variance and 100 ms arbitration window are unchanged.
A non-IMU observation arriving before its Header-time IMU history is held and
retried; Replay rejects duplicates and does not commit a partial long-gap
propagation. The estimator does not synthesize missing IMU timestamps.

Receive age uses a monotonic clock at the subscription boundary. Header
freshness, content validity, source selection and Replay acceptance are
reported independently. During an intentional rosbag pause, receive timeouts
may appear while simulated-time filter health remains paused. Before manual
activation, the first position update may wait indefinitely; after activation,
missing position updates cause DEGRADED after 1 s and LOST after 3 s.
Diagnostics uses ROS logging and its file path rather than importing the NDT
logger's PCL/OpenMP dependencies. Its color tags and throttled warning pattern
follow the existing NDT console convention. Source and state transitions print
on change; the health and actual-fusion summaries print once per second.

Health uses only enabled sources for position and longitudinal velocity age.
In EAV25 compatibility mode, the Wheel health label follows the legacy Twist
receive channel while its accepted-fusion counts retain the `WHEEL` name.
The raw EAV25 receive channel remains visible separately. `/diagnostics` keeps
the existing `eskf_localizer/state`, `sensor_health`, source, and `receive/*`
names and fields for Foxglove and audit scripts. `CompletedEvent` retains a
state snapshot needed for output publication; its copy and allocation cost
requires runtime profiling before data-path optimization.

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
| `topics.initial_pose` | `/initialpose3d` | transient-local map/base initial pose from `global_init` or a verified operator publisher |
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
The corrected I7-G study ran a normally initialized A-mode Loop10 ESKF/NDT
closure continuously from bag offset 0 through 1160 s. It recorded 23,032
accepted NDT updates and one existing NIS-gated update while remaining in
TRACKING except for a brief Bosch/VectorNav handoff. Fixed-input F2/F3/F5
shadow replay reproduced A's 542,364 causal events exactly and showed a modest
lateral-step reduction (F5 P95: 3.50 mm vs A 3.88 mm at 100 Hz). The old
920 s cold-seek slice is superseded and not used for candidate judgment. The
legacy Converter filter reduced Kistler step P95 but differs from raw inputs
by about 0.5 m/s P95; temporal correlation and covariance still prevent direct
use as repeated independent ESKF observations. See
`research/i6_9c_loop10/i7g/I7G_REAL_DATA_RESULTS.md` for the archive path,
full metrics, validity limits, and reproduction instructions.
I7-H fixes the incomplete `bfe4023` candidate source set and the A/F trajectory
selection bug, then reevaluates continuity at a common `base_link` reference.
The corrected A lateral-step P95 is 3.286 mm versus 0.533 mm for the separate
original-EKF reference window; position/velocity residual and same-Header NDT
corrections show that real `vy` and reference-point mismatch do not explain the
remaining gap. The velocity-chain audit also records that the compatibility
Twist republishes selected raw speed while formal Odometry contains posterior
15D velocity, and Observer currently mixes Odometry `vx` with compatibility
`vy`. See `research/i6_9c_loop10/i7h/I7H_METRICS_AND_VELOCITY_AUDIT.md`.

## Outputs and controls

| Parameter / service | Production name | Type |
|---|---|---|
| `topics.odom` | `localization/pose_twist_fusion_filter/kinematic_state` | `nav_msgs/Odometry`, map/base_link |
| `topics.output_candidate` | `/localization/eskf/output_candidate` | `nav_msgs/Odometry`, optional 100 Hz B/C comparison stream |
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
`mode_eskf_ndt.sh` is a short, sequential operator script, not an automated
acceptance or runtime-health test. Run it after `global_init` succeeds and the
operator accepts the initial match. It sets AHRS heading and sensor modes,
requests trigger activation, stops the initialization helpers, switches the
Observer to ESKF and prints `/eskf_state`. Each service call has a short
timeout and checks success; a rejected activation stops the remaining steps.
The ESKF node owns closed-loop and health monitoring. It logs only changes in
receive timeout/recovery, source validity, selected source and overall state;
Foxglove `/diagnostics` contains the detailed ages, fusion counts and reasons.
Operators confirm continuing localization from node logs and Foxglove.
The one-second health and fusion summaries report selected and actually fused
sources; `Rxy_yaw` means x, y and yaw measurement variance. The independent
prediction remains available after initialization; formal Odometry, Twist
and acceleration remain trigger-gated.

Static `base_link <- sensor` extrinsics come from TF2 when available, with
explicit seven-element `[x,y,z,qx,qy,qz,qw]` YAML fallbacks. They are checked
and cached at startup; TF/YAML conflicts are reported. Odometry pose, body
velocity and 6×6 covariance include the IMU-to-base lever correction.

### I7 output continuity candidates

`output.mode` accepts `A` (default), `B`, `C`, `ABC`, `AB4`, or `ABCD` at startup. A retains the
production posterior filter state, including its existing
`/localization/eskf/prediction` output. B and C additionally publish a
comparison Odometry on `topics.output_candidate`; they do not change the
production Odometry, NDT Seed, Deskew, Observer input, or TF ownership. This
keeps the feedback loop identical during the continuity comparison.
Changing B/C into the formal output requires separate closed-loop validation.

`output.formal_100hz=true` (the current production configuration) publishes
the A posterior at most once per real 10 ms selected-IMU Header slot. It
suppresses per-observation formal publishes, so no synthetic Header or fixed
output wait is introduced. Set it to `false` to restore the previous
event-by-event A publication behavior for a controlled rollback. This
setting changes only output scheduling; NDT Seed and history queries continue
to use the raw posterior state.

`ABC` keeps production A on the existing Odometry route and publishes ten
isolated comparison topics under `/localization/eskf/i7/`: B at 0 ms and 10 ms
frontier delay, plus C at 20/50/100/200 ms feedback time constants with both
0 ms and 10 ms frontier delay. The 10 ms C stream recomputes the final aligned
same-Header posterior correction from the prior predictor snapshot; it does
not relabel an older state or replay an already published candidate. All
comparison streams preserve the sensor Header slot. C covariance remains
unmodeled (NaN). The added publishers are inactive unless `output.mode=ABC`.

B uses the existing `DelayedReplay::at()` history to obtain the posterior at
one 10 ms sensor-time slot. Exact-time lookup returns the final posterior
after all committed events sharing that Header. C uses a separate `OutputPredictor`: each committed
selected IMU propagates its nominal position, velocity and attitude with the
existing IMU propagation function. At the same IMU Header time it compares
against the ESKF posterior and applies bounded first-order feedback to
position and velocity and a right-tangent SO(3) correction to attitude. The
initial candidate time constants are 0.20 s for all three channels; they have
not been tuned or validated. The predictor resets on initialization,
relocalization, selected IMU source change, time rollback, gaps above 50 ms,
and LOST. Its history is bounded to two seconds. No candidate is generated
from a wall clock during a paused replay or absent IMU data.

The candidate scheduler emits each 10 ms Header-time slot at most once, after
the selected IMU frontier has advanced at least one further output period.
This 10 ms hold gives same-Header observations an opportunity to commit before
publication; later delayed replay changes future output but never republishes
an old slot. `header.stamp` is the slot time, while the estimator frontier is
at least 10 ms newer. Slots whose IMU coverage has been lost are
skipped rather than filled by extrapolation. For B, covariance is the ESKF
posterior covariance at that slot. C has no calibrated output covariance:
its candidate Odometry covariance entries are NaN and must not be used for
uncertainty-sensitive control. The raw posterior and historical pose service
remain unchanged. Debug-level output reports slot/frontier times, tracking
error and correction magnitudes. This is a candidate implementation; no
production route change is implied by candidate-stream measurements.

`ABCD` publishes B0, C20, C50 and one new D stream at
`/localization/eskf/i7/d_joint_tau50_delay_0ms`. D uses a 50 ms critically
damped error transition for the coupled position/velocity residual and the
same error-state form for SO(3) attitude residual/rate. It retains true IMU
propagation; it does not add integral feedback or change the ESKF posterior.
The candidate covariance is NaN, and A remains the only source for formal
Odometry, NDT Seed, Deskew and Observer. The I7-C short capture failed during
global_init seed validation, so D has no valid vehicle-data comparison. The
[I7-D fusion-layer study](research/i6_9c_loop10/i7d/I7D_FUSION_LAYER_STUDY.md)
audits the original EKF AgingQueue and FAR-LIO's periodic fusion path, corrects
the earlier [I7-C assessment](research/i6_9c_loop10/i7c/I7C_FUSION_SMOOTHING_ASSESSMENT.md),
and compares a full delayed clone design with an equivalent replay design.
Its independent linear prototype passes; neither design is implemented in the
production filter. A remains the production route, and D research is paused.

The [I7-E fusion-layer ablation](research/i6_9c_loop10/i7e/I7E_FUSION_DECISION.md)
uses two recorded Loop10 high-speed windows with identical NDT/Twist inputs
in an isolated reproduction of the original 6D EKF. Changing only
`pose_smoothing_steps` from 1 to 5 lowers lateral 10 ms step P95 by 2.37× and
1.99×. This is a real contribution within that model, but it does not explain
the full ESKF-to-original-EKF gap. Independent linear E/F prototypes agree
with a batch posterior under overlapping delayed observations and rollback.
No 15D filter or production route was changed; the present single-update
DelayedReplay remains the selected production structure pending stronger
same-input 15D evidence.

The [I7-F isolated 15D study](research/i6_9c_loop10/i7f/I7F_15D_FUSION_AND_MOTION.md)
implements complete-history clone covariance (E) and original-Header replay
(F) research candidates using the existing 15D propagation and measurement
math. Deterministic delayed LiDAR and interleaved velocity tests find smaller
per-update lateral corrections, while an accepted wrong match still produces
the same eventual bias and a later recovery. The dense E prototype exceeds
the 100 Hz budget; F needs a real causal short-window performance and closed
loop assessment. A remains the only production fusion and NDT Seed path.
Controlled input tests preserve Kistler `vy` and do not support enabling an
IMU FIR from the available evidence. Reproduce the study with the independent
Release CMake build documented in its report; no ROS runtime is needed.

#### Loop10 A/B/C candidate capture (2026-11-29)

A single 600 s, 1× Loop10 capture on `map_1224.pcd` exercised formal A and all
ten isolated B/C topics while A remained the NDT Seed and production output.
All candidate streams were about 99.94 Hz with 10.000 ms median Header
interval, zero repeated or descending Headers. No candidate was routed to
Observer, Deskew, NDT Seed, TF or formal Odometry.

In TRACKING samples above 1 m/s, B with 10 ms frontier delay had 2.15 mm
P95 lateral step. C at 20 ms reduced this metric to 1.00 mm; its P95 XY
difference from the final raw A posterior was 3.56 mm. C at 50 ms had the
lowest P95 position-derivative versus body-twist discrepancy (0.181 m/s)
among tested settings, while C20 was 0.202 m/s. C100 and C200 increased
P95 difference from raw A to 16.98 mm and 34.32 mm. These are descriptive
metrics from one capture, not ground-truth accuracy or proof that the
predictor is a fully coupled motion observer. B0/B10 common-Header arrival
times differed by 10.05 ms median; their P95 same-Header pose difference was
1.68 mm. The 10 ms delay adds receive latency by design and does not alter
Header timestamps.

The A event stream contained 38,990 repeated-Header event rows across 34,322
multi-event Header groups. Its net same-Header XY correction was 2.49 mm P95
and 190.6 mm maximum; the maximum occurred during startup about 6.24 s into
the bag, consistent with a delayed NDT update, so the maximum is not
representative of steady tracking. The requested screenshot coordinate
`map XY=(-179,423)` was not covered: the nearest recorded B10 sample was about
213.8 m away. The exact displayed anomaly therefore remains unattributed.
At about 214 s the run briefly transitioned DEGRADED→LOST→TRACKING during
Bosch/VectorNav and Deskew coverage interruption; this interval is excluded
from the stable tracking-conditioned lateral metric. NDT produced 11,835 pose
messages; there were no `TARGET_TOO_SMALL` errors and one startup
`no pos_data around timestamp` wait while Deskew pose history was becoming
available.

For the next isolated study, C20 is the most conservative predictor candidate
for lateral-step reduction, while B10 is the lower-complexity option that
preserves the final posterior closely. Neither result justifies changing the
production route: the capture lacks independent truth, omits the target
anomaly location, and does not establish C covariance semantics. The latest
Release build and 37 unit/integration test cases pass, including same-Header
final posterior lookup and predictor epoch reset. Full details, CSV, plot,
configuration hashes and run evidence are in
[`research/i6_9c_loop10/I7_LOOP10_REPORT.md`](research/i6_9c_loop10/I7_LOOP10_REPORT.md).

Design sources: production EKF `timerCallback`, `pose_queue_` and
`poseMeasurementCovariance`; FAR-LIO
[`state_estimation.hpp`](https://github.com/TUMFTM/FAR-LIO/blob/ef20510316ad1f8dbf2e428e4a193f700493eccd/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/state_estimation.hpp)
and [`node.hpp`](https://github.com/TUMFTM/FAR-LIO/blob/ef20510316ad1f8dbf2e428e4a193f700493eccd/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp);
PX4 [`output_predictor.cpp`](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF/output_predictor/output_predictor.cpp);
ArduPilot [`calcOutputStates()`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.cpp);
and archived IESKF `src/geometry_ieskf/{inertial,replay,external_pose}.py`.
FAR-LIO's delay compensation and virtual observation covariance inflation
were reviewed only; virtual observations are not added to this filter.

## Validation status

The architecture closeout checks source ownership, health mode constraints,
diagnostic keys and a Release build. On 2026-11-28 the final reliability run
passed the Core and Adapter suites (22 and 10 tests), the LOST relocalization
integration test, and a deterministic ESKF/DelayedReplay comparison (1,128
records bitwise identical to the 8a9e097 reference). The runtime attempt used
the official Release binary in `REPLAY:1` at 1×. It exposed and corrected a
global_init/NDT map-path mismatch, then completed global initialization,
paused-clock activation and Observer handoff. After playback resumed, NDT
repeatedly returned `TARGET_TOO_SMALL`; LiDAR observations carried the covariance
sentinel 100 and the ESKF entered LOST. The normal closed-loop gate therefore
did not pass. GNSS 0/1/2 live behavior, EAV25/EAV26 source switching, Bosch
handoff under TRACKING, and the full Loop44 regression were not run after that
gate failed. Current release deployment remains NO-GO pending resolution of the
NDT target-size failure and successful closed-loop revalidation. Raw logs and
the phase results are archived on the added volume under
`/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i1_eskf/acceptance_2026-11-28/`.

A Release build and the current Core/Adapter/StateMachine/VelocityInputManager
tests pass. This result covers module behavior; it does not certify a new full
Loop44 regression. The following I5 replay results are historical baselines: A 60 s
Loop44 raw-bag test in ROS Domain 1 completed global initialization, activated
from `INITIALIZED`, accepted NDT updates, reached `TRACKING`, switched
`/base_observer_node`, and stopped `global_init`. It fused 1,054 LiDAR updates
with zero rejects; Bosch Header intervals were about 5.6–6.1 ms, input queue
wait about 1.0 ms and maximum Replay time 0.39 ms.
An earlier, more automated script version completed a 38.5 s replay from the
Loop44 start and remained TRACKING for another 5 s. That run validates the
underlying startup chain, not the current simplified script. Current script
verification is recorded in the I5 final cleanup report.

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
Service rejection is checked before advancing to later script steps; the
current script does not run automatic closed-loop acceptance checks.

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

Run `bash script/mode_eskf_ndt.sh` after global initialization and operator
confirmation of the initial match. It performs the manual activation sequence
and displays the current `/eskf_state`; it does not test Seed delivery or wait
for closed-loop tracking. The ESKF node monitors localization health and logs
state/source transitions. Confirm ongoing NDT feedback and localization in
Foxglove before relying on the output.

For the isolated Loop10 engineering replay, `research/i8p1/run_loop10_ros.py`
starts the ESKF stack without `global_init`. At bag offset 350 s it publishes
the recorded production EKF `map`/`base_link` pose through `ros2 topic pub
/initialpose3d` with a fresh playback `/clock` Header, then calls
`/trigger_node`. The archived EKF pose is valid only near that bag offset;
the script rejects other starts. It records the actual ROS Odometry and NDT
topics to MCAP, while preserving the original sensor Headers and map. This
replay convenience does not change the operator initialization procedure on
the vehicle. The exact message and publication time are saved in
`manual_initial_pose.log` beside each replay recording.
Do not run the replaced converter alongside ESKF: it publishes the observer
Twist/acceleration topics, and `filter_inited` does not suppress those outputs.

`/eskf_state` reports `UNINITIALIZED`, `INITIALIZED`, `TRACKING`, `DEGRADED`
or `LOST`; `/diagnostics` additionally reports `initialized`,
`publication_active`, accepted/rejected counts, processed-event Header age and
last-good Header age. Per-source receive age uses a monotonic clock and is
separate from event Header age. `IMU_CALLBACK_DIAG` reports receive gaps, queue
wait, dropped inputs and Replay timing.
Initialization and filtering continue while publication is inactive. The
`trigger_node` activation request is rejected until initialization and the
existing IMU/selected-velocity health conditions are satisfied; the first NDT
observation is monitored after activation as the closed loop starts.

The four ESKF business services are:

- `ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes "{use_lidar_pose: true, use_gnss: 0}"` — select LiDAR pose and GNSS OFF/ON/AUTO.
- `ros2 service call /trigger_node std_srvs/srv/SetBool "{data: true}"` — activate formal publication after initialization; `false` disables publication while filtering continues.
- `ros2 service call /get_historical_pose eskf_localizer/srv/GetHistoricalPose "{stamp: {sec: 0, nanosec: 0}}"` — query a retained historical state at a Header time.
- `ros2 service call /relocalize eskf_localizer/srv/Relocalize "{pose: {header: {stamp: {sec: 0, nanosec: 0}, frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}, stationary_confirmed: true}"` — static, operator-confirmed reinitialization from a fresh global_init result. Missing speed is not static evidence.

Typical startup order is sensors and `/clock` (when replaying), ESKF/AHRS,
`global_init`, NDT/Deskew, wait for a valid initial pose and inspect the match,
then run the activation script to bootstrap NDT and establish tracking. For a stationary correction, keep the vehicle stopped,
run `global_init` again, verify its fresh result, then call `/relocalize` with
that result and `stationary_confirmed: true`. The old transient-local pose is
not accepted as a new relocation.

### I7-I isolated FAR-LIO comparison

The research-only [I7-I adapter](research/i6_9c_loop10/i7i_far_lio/README.md)
links the pinned original FAR-LIO 3D Kinematic StateEstimation library and
provides a bounded offline replay, common-frame analysis, and an isolated
Observer posterior-velocity contract test. It does not alter production
fusion or output routing. Its existing exploratory comparison lacks raw
independent sensor channels and independent localization truth; see the
[report](research/i6_9c_loop10/i7i_far_lio/REPORT.md) before interpreting the
smoothness numbers.

### I8-A periodic fusion candidate

The optional `eskf_periodic_candidate` library reuses the existing 15D ESKF
propagation, sensor observation models and DelayedReplay for an isolated 100 Hz
cached-observation route. The production node does not link it. See the
[design and audit notes](research/i6_9c_loop10/i8a_periodic_fusion/DESIGN.md)
for its time and covariance semantics, reference implementation differences,
the I8-A1 audit closure table, remaining correlated-observation and delayed
history risks, and deferred tests. I8-A1 builds the research candidate and
test target but does not execute tests or validate the algorithm. The default
production event route and its output topics remain unchanged.
I8-A2 adds physical-Header watermarks across cache invalidation, independent
LiDAR/velocity reuse policies, and separate gate/update covariance diagnostics.
I8-A3 runs Core, Adapter, and Periodic Release tests and adds a bounded offline
replay entry with A, F5, single-use, FAR-reference, bounded-information, and
bounded-information plus raw-Header high-rate velocity modes. Replay writes
full 15D states and 15x15 covariances, event/update diagnostics, reuse counts,
reject reasons, and timing to three CSV files. Its maximum window is 120 s;
this is still fixed-input replay, not closed-loop NDT validation. See the
[design note](research/i6_9c_loop10/i8a_periodic_fusion/DESIGN.md) and
[I8-A3 run record](research/i6_9c_loop10/i8a_periodic_fusion/I8A3_RESULTS.md).

### I8-B3 isolated velocity-preprocessing evaluation

The [I8-B3 report](research/i6_9c_loop10/i8a_periodic_fusion/I8B3_RESULTS.md)
compares A and Converter-style V1H at unchanged physical Kistler Headers and
R=0.26. It includes band-specific dynamic response, correlated innovations,
fixed-NDT recovery interventions and screened GNSS residuals. V1H remains a
research candidate: speed-spike propagation, missing Header-only timeout reset
and correlated-observation covariance semantics require further work before
production use. The offline `i8b2_replay --i8b3-stress` flag is never used by the
production node. No ROS output route or production filter parameter is changed.

### Adaptive NDT T8 UDF and mask evidence

The 2026-12-11 T8 follow-up qualifies a local unsigned point-set distance lattice on three normal frames and screens NDT A0 on six conditions across all 89 continuous Headers. The field is not a signed TDF and its 5.9–12.4 s per-frame construction prevents broader replay; NDT masks show little median lateral change and remain one-bend sensitivity evidence. Results, limits, and source-covariance ablation gap are recorded in [the fixed-input experiment report](docs/adaptive_ndt_20261210/12_NEW_METHODS_EXPERIMENTS.md), [the B2/T8 report](docs/adaptive_ndt_20261210/14_B2_T8_CAUSAL_SUPPORT.md), and [the research index](docs/RESEARCH_INDEX.md).
