# I7-H smoothing metrics and velocity-chain audit (2026-11-30)

## Repository integrity

Commit `bfe4023` was not independently buildable. It committed a new
`ReplayCandidate::pruneBefore()` that referenced `base_imu_` and `heldAt()`,
and committed the full-capture replay caller using the six-argument
constructor, while leaving their declarations and implementations in the
working tree. Building a clean archive of `bfe4023` reproduced all three
compiler errors.

The required I7-F source is now treated as one unit: the constructor and
optical extrinsics, `base_imu_`, ordered ticks, `heldAt()`, suffix rebuilding,
transactional rollback, arbitrary-Header insertion, matching header changes,
and the subtick regression test. The isolated Release build produces
`i7f_candidates`, `i7f_motion`, `i7g_real_replay`, and
`i7g_full_capture_replay`. The candidate test covers a 25 ms optical Header
between 20 and 30 ms IMU ticks, rollback, pending factors and history pruning.

The full-capture writer now emits 17 significant digits. Its A trajectory
uses the `DelayedReplay` A state explicitly; only F2/F3/F5 use the
`ReplayCandidate` state. The previous analyzer selected `F_*` columns for the
row labelled A, so it evaluated F1 rather than the explicit A columns. F1 was
numerically close, but this was an invalid baseline selection and is fixed.

## Velocity chain

### Original production chain

1. `ekf_converter` accepts Kistler raw `velocity_raw.x/y`, rejects one special
   stuck-zero case against Wheel, and sends each axis through an independent
   three-state constant-acceleration filter. The filter uses the sensor Header
   for updates, predicts to the selected IMU Header on a 10 ms wall timer, and
   resets after a one-second gap. Below 1 m/s filtered `vx`, Wheel supplies
   `vx` and `vy` is forced to zero. Otherwise filtered Kistler supplies both.
2. Converter publishes `base_link` Twist stamped with the selected IMU Header.
   Its `0.01` covariance is a fixed interface value; it is not the
   three-state filter's propagated posterior covariance. Kistler/status and
   wheel-dependent branches can raise it to `50`.
3. The original 6D EKF consumes only `vx` and `wz`; Kistler `vy` is not a
   filter state or observation. The EKF Odometry therefore reports its
   posterior longitudinal velocity and a model-implied zero lateral velocity.
4. In EKF mode, `base_observer` builds its state from EKF Odometry `vx` but
   deliberately replaces `vy` with the latest Converter compatibility Twist.
   It then applies its axle/reference-point velocity transforms. Consequently
   the old control-facing state was already a mixed posterior/raw-preprocessed
   velocity product.

### Current ESKF chain

Kistler and Wheel adapters preserve their source Headers and convert directly
to base-frame observations. `VelocityInputManager` implements the existing
high-speed Kistler / low-speed Wheel `vx` arbitration and always retains valid
Kistler `vy`. Both enter `DelayedReplay` at their original Headers; the formal
Odometry twist is computed from the 15D posterior map velocity at `base_link`,
including attitude, gyro bias and lever-arm angular velocity.

The compatibility path is different. On each successfully fused speed event,
`StateEstimator::fusion_.velocity` caches the original selected measurement
and a scalar interface variance (`0.26` for Kistler, Wheel variance plus
`0.25`). `rawMotion()` checks freshness, then `publishRawMotion()` republishes
that cached `vx/vy` at the *current selected IMU Header*. It is neither the
15D posterior velocity nor an interpolation of the measurement to that Header;
the angular rate is the current selected raw IMU rate without posterior gyro
bias removal or base-point lever compensation. Its shared scalar covariance
does not describe temporal extrapolation, cross-axis correlation, or posterior
uncertainty.

`base_observer` still combines Odometry `vx` with compatibility `vy` in EKF
mode. Therefore current Observer `vy` bypasses the ESKF posterior even though
formal ESKF Odometry contains a valid posterior `vy`. This is a compatibility
semantic defect, but production routing is intentionally unchanged in I7-H.

Git history from the first ESKF import through `bfe4023` contains no
`velocity_sensor_filter` or equivalent Converter three-state filter in the
ESKF package. It was not removed by the production refactor; direct raw
measurement fusion and a raw compatibility publisher were the ESKF design
from its initial import. The missing Converter behavior is preprocessing,
10 ms extrapolation, gap reset and health/covariance signalling—not a lost
ESKF posterior-velocity filter.

## Corrected continuity metrics

I7-G's 542,364-event capture was replayed without rosbag or ROS. All candidates
use identical 10 ms slots and full numeric precision. ESKF positions were
shifted from the IMU origin to the common planar `base_link` origin using the
production lever `(1.465, 0.172) m`. Position increments were compared with
the midpoint posterior velocity integrated over the slot, including the yaw
lever derivative. The old EKF CSV is already `base_link` and was not shifted
again. It covers a separate 40 s high-speed interval, so it is a distribution
reference rather than synchronized ground truth.

| Metric P95 | A | F2 | F3 | F5 | original EKF |
|---|---:|---:|---:|---:|---:|
| base lateral step | 3.286 mm | 3.079 | 3.022 | 2.979 | 0.533 mm |
| lateral position−velocity residual | 3.214 mm | 3.005 | 2.902 | 2.835 | 0.533 mm |
| acceleration norm | 5.59 m/s² | 5.35 | 5.27 | 5.24 | 4.88 m/s² |
| jerk norm | 846 m/s³ | 784 | 771 | 767 | 397 m/s³ |
| yaw step | 1.625 mrad | 1.624 | 1.623 | 1.620 | 0.087 mrad |

At the IMU origin, A lateral-step P95 is 3.876 mm. Correct base-point
alignment lowers it to 3.286 mm, so the earlier approximately 7.3× ratio
becomes approximately 6.2×. Reference-point mismatch explains about 15% of
the ESKF P95, not the remaining gap. A's integrated lateral-velocity component
is 1.198 mm P95, while its lateral position/velocity residual is 3.214 mm.
The old EKF CSV has `vy=0`, hence nearly zero integrated lateral component by
construction; that makes absolute lateral step an unfair sole metric, but real
ESKF `vy` still does not explain the residual.

For A's 23,032 accepted LiDAR updates, the actual same-frontier correction has
lateral P50/P95/P99/max `0.811/3.973/5.546/98.244 mm`; its P95 closely matches
the 100 Hz lateral consistency residual. This is direct evidence that most of
the remaining high-frequency lateral discontinuity is posterior observation
correction, with additional attitude discontinuity, rather than ordinary
integrated side-slip motion. F2/F3/F5 reduce the residual and jerk monotonically
but leave a large gap to the old model; I7-H does not select them for production.

## Complete FAR-LIO route feasibility

A complete comparison is feasible only as a separate estimator, not as a
drop-in replacement for one ESKF update. The useful baseline is FAR-LIO's 3D
EKF Kinematic component, followed by 3D NonHolonomic and SingleTrack
ablations. The full route must retain its `StateEstimation`, StateMachine,
IMUHandler, VehicleModelHandler, DelayCompensation, periodic fusion,
measurement covariance adaptation, hard outlier counters and residual
clipping. Its fixed-period state, Euler-angle error model, body velocity state,
cached-observation reuse and output time convention are fundamentally
different from the 15D error-state, bias-estimating, original-Header replay
used here.

Kistler should enter the FAR-LIO external linear-velocity measurement as
`vx/vy` with its status and source covariance; Wheel remains the vehicle-model
input and low-speed fallback. NonHolonomic's forced `vy=0` is unsuitable as
the only racing model. SingleTrack needs steering, wheel radii, axle distances
and tire-scale calibration before it is a valid comparison. Kinematic provides
the cleanest first test of measured Kistler side slip without silently adding
a zero-side-speed constraint.

The independent comparison should replay the existing I7-G causal baseline
through an adapter at a fixed 100 Hz model clock, preserving source Headers and
recording measurement age before DelayCompensation. Run Kinematic first, then
NH/SingleTrack as explicit vehicle-model ablations. Export a common
`base_link` 100 Hz trajectory and the same position/velocity residual,
same-time correction, attitude and jerk metrics used here. Also report
accepted/clipped observations, repeated uses per physical measurement,
adaptive R, state age and CPU. NDT input must remain frozen so FAR-LIO output
does not feed registration during this independent comparison. This isolates
the full framework's value while exposing its repeated-measurement correlation
and delay-compensation feedback instead of hiding them behind a smoother path.

## Decision

Keep production A, the current 15D core and output route unchanged for this
phase. The next engineering correction should first define whether Observer is
supposed to consume formal Odometry `vy` or raw compatibility `vy`, then update
the interface and covariance contract with a focused closed-loop test. FAR-LIO
is worth a separate complete-framework baseline; isolated FIR, covariance or
vehicle-model fragments should not be copied into production before that test.
