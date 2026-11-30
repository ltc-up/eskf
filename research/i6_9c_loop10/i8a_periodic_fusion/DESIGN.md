# I8-A periodic fusion candidate: design and audit boundary

## Source change record

`include/eskf_localizer/periodic_fusion_candidate.hpp` and
`src/periodic_fusion_candidate.cpp` define the independent candidate and its
single-epoch cache/tick API. `delayed_replay.hpp/.cpp` add optional virtual
event provenance, diagonal-R override, age scale and residual clipping;
three-argument events retain their original defaults. `CMakeLists.txt` builds
the candidate as a separate library and compiles
`test/test_periodic_candidate.cpp` when testing is enabled. `README.md` links
this design. No ROS node, service, launch, production YAML or default route
was changed.

This is a **15D ESKF research candidate**, not a FAR-LIO port and not a
production route. `eskf_periodic_candidate` links `eskf_core` and is not linked
by `eskf_node`. The default event-mode A, its `DelayedReplay`, 15D process
noise, GNSS 0/1/2, NDT Seed, Deskew, Observer and output topics remain active
unchanged. No test or replay result is claimed by this design document.

## Reference behavior reviewed

- Original production EKF: `ekf_localizer/src/ekf_localizer.cpp`,
  `src/ekf_module.cpp`, `src/measurement.cpp` and `pose_smoothing_steps`
  configuration. It makes a fixed-frequency prediction and distributes a
  physical pose update across AgingQueue steps in an augmented delayed state.
  This is a separate mechanism; I8-A does not rename F split-likelihood fusion.
- FAR-LIO at `ef20510316ad1f8dbf2e428e4a193f700493eccd`:
  `tam_state_estimation_node/node.hpp` `model_update_callback()` compensates
  each cached odometry observation at each 100 Hz timer tick, multiplies its
  pose covariance by `1 + virtual_scale * age`, then updates the state;
  `function_queue_callback()` snapshots the valid measurement vector, calls
  predict, then update. `state_estimation.hpp` checks input validity and hard
  velocity outliers. `submodules/imu_handler.hpp` manages primary IMU handling.
  `kalman_filter/base.hpp` maintains adaptive measurement covariance and
  validity-transition inflation; `helper/outlier_rejection.hpp` clips bounded
  residuals. TAM `tum_helpers_cpp/delay_compensation.cpp` uses a one-second
  output-state FIFO to shift cached observations to the present.

## Candidate math and timing

The candidate accepts *real* selected IMU samples into the original
`DelayedReplay`. It caches each latest physical LiDAR, Kistler and Wheel
observation instead of immediately fusing it. A tick is permitted only at
`last_tick + 10 ms` and when the real IMU frontier covers that time. For a
physical observation at `t_o` and tick at `t_k`, the replay history provides
`x_o` and `x_k` on the same 15D trajectory. For the base pose,

`p_z,k = p_z,o + (p_base,k - p_base,o)` and
`R_z,k = R_z,o (R_o^T R_k)`.

For each selected velocity axis, `z_k = z_o + h(x_k,u_k)-h(x_o,u_o)` uses the
existing Wheel/Kistler observation model and its lever arm. No zero lateral
velocity constraint is introduced. Each virtual update is a distinct replay
event at `t_k`; `physical_origin_stamp_ns` records `t_o`. The nominal state,
SO(3) reset, 15x15 Joseph covariance and sensor physical/NIS gates remain
the existing core implementation. A true IMU gap makes `ingestImu` fail under
the existing interval rule; the caller must supply a new validated epoch via
`reset`, which clears all cached observations. No timestamp is forged to bridge
a real gap.

`TickResult` carries the full 15D posterior and a `base_link` pose, map-frame
base velocity and body angular rate at the same tick Header. Pose and velocity
covariances are Jacobian projections of the 15D posterior, including lever-arm
and gyro-bias terms. They omit instantaneous IMU sample noise; consumers must
not advertise them as a complete independent twist sensor covariance.

The optional virtual-event metadata has defaults of R scale 1, no covariance
override and no clipping, preserving production A's path. For the candidate,
`R_virtual = max(R_model, R_measured_or_adaptive) * (1+10 age_s)` on the diagonal
for LiDAR. Kistler/Wheel keep their model R, as FAR's 3D velocity channel
uses static R. Pose R rises on a validity
transition and decays to the measured floor. Residual clipping is enabled
only on virtual updates, after the existing physical checks. The period,
maximum age (1 s) and age scale are explicit `Config` fields, not production
YAML parameters.

## Limits requiring independent audit

This first candidate intentionally retains the source physical gates and NIS
thresholds, so it is **not bitwise FAR-LIO**. FAR uses a fixed-step 3D
Kinematic EKF, a FIFO-interpolated output delta and channel-wise adaptive R;
I8-A uses true IMU Header propagation, replay-history state deltas and the
existing 15D measurement models. All compensated measurements are formed from
one pre-update state, but DelayedReplay submits them sequentially rather than
as FAR's stacked measurement update. Nonlinear linearization/order effects
must be quantified. The input managers still select Bosch or
VectorNav and Wheel/Kistler before this candidate receives data. This isolates
the fusion scheduler; it does not test a different input arbiter.

GNSS remains an original-Header DelayedReplay event; the existing upstream
OFF/ON/AUTO and region decision must be applied before `ingestGnss`. This
candidate does not turn GNSS into a repeatedly reused virtual pose.

Repeated virtual updates reuse one physical observation and are correlated.
Age scaling and adaptation reduce its weight but do **not** prove an
information-consistent bound on cumulative updates. This must be audited
against a single-use baseline and a reliable position reference before any
production connection. Other review points: physical-Header retention under
history pruning, delayed same-time events, SO(3) compensation order, abrupt
source switch, adaptation after long gaps, stale Wheel/Kistler channels,
replay CPU/memory growth and the meaning of 100 Hz covariance. `TickResult`
is an internal posterior at an IMU-covered time, not a publisher contract.

## Deferred tests (not run in I8-A)

Compile the `test_periodic_candidate` target now; run it only after independent
source audit. Then use I7-G's full causal data to compare event A and periodic
candidate at the same 100 Hz slots, with fixed NDT inputs and real IMU gaps.
Track absolute-reference error on qualified, time/lever-aligned GNSS/INS
segments, lateral position/velocity residual, attitude/rate consistency,
correction size and absorption time, jerk, NIS/gates, R and P, output state
age, replay cost, allocation and queue delay. Retain old EKF and full FAR-LIO
as reference baselines. Only then consider 9D/12D-G/12D-A/15D state-model
ablation with independent Q and observability review; no state dimension was
changed in I8-A.
