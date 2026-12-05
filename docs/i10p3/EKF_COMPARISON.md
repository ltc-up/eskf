# I10-P3 E1: production EKF and research ESKF source comparison

Sources inspected: production `auto-eagle` at `dfea8809` (with pre-existing local changes) and the external research `eskf_localizer` parent `63035c9`. Line numbers refer to those checkouts. This document compares mechanisms and parameter contracts; it does not assert that either filter is ground truth.

## 1. Input and fusion call chains

Production:

```
NDT pose  -> EkfLocalizer::callbackNDT            ekf_localizer/src/ekf_localizer.cpp:510
          -> covariance policy                   ekf_localizer.cpp:551-576
          -> EkfModule::measurementUpdatePose    ekf_module.cpp:210 (delayed, 3D pose)
Kistler + Wheel -> ekf_converter/src/ekf_converter.cpp
          -> wheel_rad_callback                  ekf_converter.cpp:341
          -> kistler_callback/status_callback    ekf_converter.cpp:478 / 506
          -> twist_pub_callback                  ekf_converter.cpp:379 (low-speed switch, covariance)
Twist  -> EkfLocalizer::callbackTwistWithCovariance ekf_localizer.cpp:691
       -> EkfModule::measurementUpdateTwist         ekf_module.cpp:318 (delayed vx,wz)
Timer  -> predictWithDelay(100 Hz)                     ekf_localizer.cpp:220, ekf_module.cpp:187
```

Research:

```
IMU      -> EskfNode -> StateEstimator::processSelectedImu -> DelayedReplay
Kistler  -> VelocityAdapter::checkedOptical (status age/validity, zero-resultant fault)
         -> VelocityInputManager::ingestOptical (1.0 m/s arbitration)
Wheel    -> VelocityAdapter::wheel (radius 0.30672 m, steering scale 1.10430802e-4)
         -> VelocityInputManager::ingestWheel (suppression only after a fused Kistler x)
LiDAR    -> LidarObservationManager::evaluate/update
         -> DelayedReplay::step -> josephUpdate
Output   -> StateEstimator::current()/status(); HealthMonitor and FusionCache are derived state
```

## 2. State, prediction and process noise

| Item | Production EKF | Research ESKF |
|---|---|---|
| Nominal state | `[x,y,yaw,yaw_bias,vx,wz]` (`ekf_module.cpp:60-86`); z/roll/pitch maintained by independent 1D filters (`ekf_localizer.cpp:844-876`) | 15D error state `[δp,δv,δθ,δbg,δba]` (`eskf_state.hpp`), map-frame IMU origin, right-multiplied SO(3) error |
| Prediction | `x += vx·cos(yaw+bias)·dt`, `y += vx·sin(yaw+bias)·dt`, `yaw += wz·dt` (`state_transition.cpp`) | Midpoint IMU propagation with gravity `[0,0,-9.80665]`, gyro/accel bias subtraction (`imu_propagation.cpp:17-93`) |
| Process noise | discrete Q from `proc_stddev_{yaw,vx,wz}_c·dt`; defaults 0.005 / 10.0 / 5.0 (`ekf_localizer.param.yaml:26-28`); velocity essentially unconstrained over one step | continuous densities gyro 0.005, accel 0.1, gyro RW 1e-4, accel RW 1e-3 (`imu_propagation.hpp:20-31`), mapped through F and G with bias random walks |
| Interval bound | fixed 100 Hz timer; `ekf_dt_` from configuration | `max_interval_s = 0.025`; `DelayedReplay` subdivides longer IMU gaps |
| Attitude/position coupling | none: yaw does not affect vx/vz processing, and roll/pitch never enter the planar prediction | direct: attitude error enters the gravity term of δv, so an uncorrected tilt produces horizontal acceleration |

The production `proc_stddev_vx_c = 10.0 m/s` makes the vx channel nearly a random walk within each predict step. Wheel vx is the only direct velocity observation, so at standstill it pins vx to 0 while yaw/position remain driven by LiDAR pose. There is no accelerometer term, so a wrong LiDAR attitude cannot create a horizontal acceleration in production.

## 3. LiDAR position and attitude handling

Production (`callbackNDT`, `ekf_localizer.cpp:510-587`; `measurementUpdatePose`, `ekf_module.cpp:210-305`):

- Measurement is planar `(x, y, yaw)` with `C` selecting those three states (`measurement.cpp:20`).
- Incoming covariance is policy-scaled: if `covariance[0] >= 3.0`, XYZ ×1.5 and RPY ×1.2; otherwise XYZ ×0.05 and RPY ×0.0005 (`ekf_localizer.cpp:551-576`). Values ≤1e-6 or >15 are rejected.
- `R` is further multiplied by `pose_smoothing_steps = 5` (`measurement.cpp:38-45`, YAML line 16-22 region).
- Mahalanobis gate uses `pose_gate_dist = 10000`, i.e. effectively disabled (`ekf_localizer.param.yaml:16`).
- yaw residual is normalized around the current yaw before the delayed update.
- z, roll and pitch are updated only in the separate 1D filters from the same accepted LiDAR pose; they never feed back into x/y/vx.

Research (`lidar_pose.cpp`, `lidar_observation_manager.cpp`, `delayed_replay.cpp:100-320`):

- Measurement is full 6D base pose with `H` including the IMU lever arm.
- Fixed `R = diag(0.25 m² × 3, (1°)² × 3)` in the G0/G1 calibrated-fixed configuration.
- Physical gate 5 m / 5° precedes the fixed-reference NIS gate `22.457744`; recovery confirmations and bounded XY inflation are optional.
- Subspace projections are applied to residual, Jacobian and covariance together; Joseph update preserves PSD.
- Physical-gate or NIS rejection commits the event header time but performs no correction; the observation manager records `PendingRecovery`.

Consequence: production treats NDT position/attitude as a low-noise direct observation of a planar state that cannot couple attitude error into translation. The ESKF trusts a physically bounded 6D pose and then propagates on IMU; attitude uncertainty therefore has a translation effect through gravity. This is the structural reason the B1 `attitude_only` ablation can free-drift once position corrections are removed: the retained attitude corrections are applied, but any residual tilt bias integrates into horizontal velocity and position through the accelerometer.

## 4. Wheel and Kistler static/low-speed arbitration

Production converter (`ekf_converter.cpp`):

- `kistler_stst = (msg->stst > 0) ? false : true` (`:506-509`), i.e. healthy only when raw `stst <= 0`. At standstill the raw status is `1`, so the converter considers Kistler status invalid.
- `twist_pub_callback` (`:379-476`) selects the published vx by a filtered-Kistler threshold: `if (filtered_vx < 1.0) { linear.x = wheel_vx; linear.y = 0; z = 0; } else { filtered Kistler vx, vy }` (`:437-449`).
- Covariance arbitration (`:451-471`): 0.01 when the filter is initialized and `(kistler_stst || (kistler_stst == 0 && wheel_vx <= 7.0))`; 50.0 for `wheel_vx > 7` with invalid status, `> 10`, or the final fallback. `covariance[14] = 0.01` for wz.
- Zero-resultant fault: if `|resultant| < 1e-3` and the wheel-derived speed differs by more than 5 m/s, the Kistler sample is discarded (`:488-497`).
- Wheel formula: rear mean angular rate × radius × `cos(steering · 1.10430802e-4)`; wheel covariance 0.01 for vx/vy (`:341-373`).

The production EKF consumes only `(vx, wz)` (`twistMeasurementMatrix`, `measurement.cpp:29`) and has no lateral state, so the converter's `linear.y = 0` never enters the filter. At standstill, wheel vx=0 is published with σ=0.1 m/s and fused with a disabled twist gate. `threshold_observable_velocity_mps = 0.0` (`ekf_localizer.param.yaml:45`) means the `< threshold` deweighting branch in `callbackTwistWithCovariance` (`ekf_localizer.cpp:721-723`) never triggers, so the zero measurement is not suppressed.

Research (`velocity_adapter.cpp`, `velocity_input_manager.cpp`, `wheel_velocity.cpp`):

- Kistler status must be fresh within 250 ms and exactly 0; otherwise `STATUS_STALE` / `STATUS_INVALID` (`velocity_adapter.cpp:43-70`). The same zero-resultant vs wheel 5 m/s check exists (`:59-63`).
- Low-speed arbitration: Kistler `vx >= 1.0` selects both axes; below 1.0 only the lateral (vy) component is selected and wheel vx is the pending longitudinal source (`velocity_input_manager.cpp:25-52`).
- Wheel vx is suppressed only when a Kistler x component was actually fused and the last Kistler vx was ≥1.0 within 100 ms (`velocity_input_manager.cpp:54-75`).
- Wheel observation `R = adapter variance + 0.25 m²` (σ≈0.51) and rejects near-zero inconsistencies (`wheel_velocity.cpp:8-9`), so a stationary wheel zero is fused but with much less weight than production's σ=0.1.
- No ZUPT or zero-velocity pseudo-measurement exists. Stationary evidence (≤0.2 m/s, gyro ≤0.05 rad/s, 100 ms freshness) in `state_estimator.cpp:632-658` only gates relocalization/reset; it does not constrain the filter.

Net static behavior: both backends fuse wheel vx≈0 and reject Kistler at standstill, but production also has no lateral state and no gravity coupling. The ESKF leaves lateral velocity, attitude and biases observable only through LiDAR or dynamic Kistler samples. With LiDAR XY suppressed (B1), those directions are weakly constrained; with all LiDAR corrections suppressed (B2), only wheel vx remains.

## 5. Gating, replay and consistency

| Item | Production EKF | Research ESKF |
|---|---|---|
| Pose gate | `pose_gate_dist=10000` (disabled) | physical 5 m/5°, reference NIS 22.457744, actual NIS |
| Twist gate | `twist_gate_dist=10000` (disabled) | Wheel residual/NIS and near-zero consistency checks; Kistler residual ≤5 m/s |
| Delayed update | extended-state Kalman filter with `extend_state_step=15`; Header-time `delay_step` | bounded 500 ms `DelayedReplay` over all sensor events; deterministic re-simulation of the suffix |
| Retroactive decision | not represented in source | `ReplayResult::revised_decisions`; `StateEstimator::complete` now repairs HealthMonitor counters, last-good time and FusionCache when a revised decision changes |
| Event trace | none | optional per-event trace; the new `revised` column counts revised decisions per inserted event (runs before this change have the old schema) |

## 6. Structural conclusion for I10-P3

1. The production EKF contains no static drift suppression beyond wheel vx≈0 and heavily trusted NDT pose. It does not contain a hidden gravity/attitude static fix that the ESKF is missing.
2. The ESKF's static drift mechanism is architectural: 6D LiDAR attitude is fused into a state whose prediction integrates accelerometer measurements against a gravity model, and neither backend has a zero-velocity constraint (ZUPT). When LiDAR corrections are restricted or removed, attitude/bias errors integrate into horizontal motion.
3. Production's tighter trust in the front end (covariance ×0.05/×0.0005, gates 10000) is effective only while the front end is correct; it cannot be imported as a safety argument. The ESKF's gating/recovery policy is a deliberate difference, not a defect proven by production behavior.
4. The transferable mechanisms are the delayed pose/twist queues and independent attitude channels; no inspected production code supports importing a fitness threshold or a zero-speed lock as the ESKF static remedy.
