# I8-B1: Kistler observation and ESKF correction audit

Date: 2026-12-01

## Finding: A4 correction statistics were frontier deltas

In `replay_i8a3.cpp`, A4 captured `baseline.current()` before `DelayedReplay::ingest()` and again after it. `DelayedReplay::ingest()` inserts an event at its Header, reconstructs the affected retained suffix, and commits the replayed snapshots. Therefore the A4 `correction_15` and diagonal-P differences are net **frontier before/after submit** changes. They can include the event-time observation update plus repropagation of later events. They are not the pure state or covariance changes at the observation Header.

Consequently, the A4 Kistler position P95 of 61.61 mm and LiDAR position P95 of 11.59 mm are withdrawn as measurement-only corrections. They must not be interpreted as a direct Kistler lateral position correction or compared as per-observation physical update magnitudes. The corrected A4 report preserves their legacy values under the explicit `frontier delta` label.

The replay core now has an opt-in `ObservationUpdateTrace`. It snapshots the state immediately before and after the inserted observation's Joseph update, after propagation to that observation's Header and before replaying later events. It records the actual linearized H, applied innovation, raw innovation, update/gate R, S and full prior/posterior P. Existing production callers use the default null pointer and do not copy states. If a later replay step fails and the transaction rolls back, the trace is cleared so an uncommitted temporary update cannot be reported as accepted.

The offline replay writes a separate `*.observation_updates.csv` containing exact-header deltas for IMU-origin and base_link positions, base-frame forward/lateral/z corrections, velocity, right-tangent attitude, both biases, full covariance and linearization data. Frontier timestamps, frontier age and replayed snapshot count remain separate fields. The analyzer reports signed and absolute body-axis quantiles, p50/p95/p99/max update magnitude, accepted update frequency, prior Ppv/Pp-theta/Pp-bg block norms and reconstructed gain block norms by window and channel. This separates per-update magnitude from event rate; it does not equate high-frequency cumulative influence with one low-frequency update.

## Real causal replay results

The read-only archive is at `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/`. It was reprocessed from the original seed through 1142 s in A mode, selecting the same six A4 windows. All 535,698 events matched the archived A results: accepted/fused flags had zero mismatches; maximum state errors were `3.5e-13 m` position, `2.7e-13 m/s` velocity, `4.1e-14 rad` attitude, `4.8e-15` accel bias and `1.8e-15` covariance. No raw bag or map was copied. The 46,295 update records are in the temporary `/tmp/i8b1_A_observation_trace.observation_updates.csv`; durable per-window summaries are in [I8B1_PURE_UPDATE_SUMMARY.csv](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i8a_periodic_fusion/I8B1_PURE_UPDATE_SUMMARY.csv>); see also [the converter spectral summary](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i8a_periodic_fusion/I8B1_CONVERTER_SPECTRAL.csv>).

Across the six windows, the median per-window P95 **actual exact-header** correction magnitudes were:

| Update | Rate | Position norm P95 | Body forward P95 | Body lateral P50 | Body lateral P95 | Body lateral P99 | Largest lateral update |
|---|---:|---:|---:|---:|---:|---:|---:|
| Kistler vx + vy joint update | 248.85 Hz | 2.65 mm | 2.32 mm | 0.76 mm | 2.12 mm | 2.80 mm | 5.07 mm |
| NDT | 20.00 Hz | 11.19 mm | 4.04 mm | 1.50 mm | 3.85 mm | 4.25 mm | 5.89 mm |

The largest-lateral column is the maximum observed across the six windows; other quantiles are medians of each window's quantile. Kistler had no rejected updates in the six selected windows; median window NIS P95 was 2.19. NDT had no rejects in these windows; median window NIS P95 was 0.67. These are accepted-update statistics, not localization accuracy.

Every archived high-speed Kistler input in the six windows sets both axis flags, so the live filter performs a **joint two-axis update**. For attribution only, the analyzer applies each residual row through the full joint `K=P HᵀS⁻¹` and reports the resulting first-order row component. This preserves the actual joint covariance and innovation geometry; it is not a pair of independent nonlinear updates. The row contributions reconstruct the joint update to a median P95 state-vector residual below `4e-14` (worst `5.5e-14`) before manifold/reference-point reporting.

| Kistler joint-gain row component | Forward P95 | Lateral P95 | Lateral P99 | Largest lateral | Lateral absolute sum per second |
|---|---:|---:|---:|---:|---:|
| vx row | 2.32 mm | 0.024 mm | 0.034 mm | 0.106 mm | 0.00213 m/s |
| vy row | 0.027 mm | 2.12 mm | 2.80 mm | 5.06 mm | 0.218 m/s |

Thus lateral update displacement in this dataset is almost entirely assigned to the Kistler vy row, while vx contributes predominantly to forward position correction. The high per-second absolute sum for vy comes from about 249 updates/s; it is a sum of correction magnitudes and does not equal net track motion. Median signed lateral sum was `-0.0154 m/s` for the combined Kistler update and `-0.0121 m/s` for NDT. Per-update magnitudes and per-second absolute accumulation must be read together.

The median P95 prior cross-block norms were similar across channels: for Kistler, `||Ppv||F=0.0131`, `||Ppθ||F=1.72e-4`, `||Ppbg||F=2.21e-6`; for NDT, `0.0123`, `1.59e-4`, `2.06e-6`. The median P95 position-row gain norm was `0.00496` for the two-row Kistler update and `0.487` for NDT's six-row update. These Frobenius norms have different measurement dimensions/units, so they are descriptive within each observation model and not a direct scalar comparison of sensor trust. The Kistler measurement model has no direct position observation: its p correction arises through P cross-covariance (primarily p-v here), whereas NDT directly observes position and attitude.

Wheel was absent in all six high-speed windows; there is no Wheel correction estimate to report from this dataset.

## Original Converter speed preprocessing

The existing Converter filter was replayed from the same Kistler event stream using its actual three-state model. Signals were compared at common 100 Hz Header-aligned slots in the six windows. Median raw/filtered absolute speed-step P95 was `0.692/0.0819 m/s` for vx and `0.682/0.0818 m/s` for vy; filtering therefore cuts this sampled step statistic by about 8.4×. Median P99 was `0.909/0.105 m/s` and `0.897/0.108 m/s`, respectively.

The filter is not a simple low-pass at all frequencies. Median filtered/raw power ratios were:

| Axis | 0.2–1 Hz | 1–5 Hz | 5–15 Hz | 15–40 Hz |
|---|---:|---:|---:|---:|
| vx | 0.79 | 1.22 | 0.110 | 0.0147 |
| vy | 0.78 | 0.87 | 0.121 | 0.0151 |

Its reconstructed 0.5–5 Hz phase-slope delay was about 53 ms for vx (41.6–67.0 ms across windows) and 50 ms for vy (44.2–59.8 ms). Coherence medians in the fitted band were 0.77 and 0.71. This is filter response at the Kistler Header; the original Converter later calls `get_velocity()` at the selected latest IMU Header and extrapolates forward, so this estimate is not a measurement of full ROS publication latency. The saved `converter_replay.csv` is a 25 s sample and does not cover all six windows; the committed analyzer reproduces the full-window results from the archived event trace.

This supports an isolated V1 study as a potentially effective high-frequency speed-noise reduction mechanism, but it also shows roughly 50 ms response lag and that vx power in 1–5 Hz can increase. It is not ready to feed the ESKF: the filter output is temporally correlated with the same raw Kistler samples and would need an explicit covariance/measurement model. Do not copy its `sigma_r=0.01` or substitute it as independent data. The current ESKF uses raw Header-time Kistler with per-axis `R=0.26 (m/s)^2`; all current-window updates passed the configured checks, and these statistics alone do not justify V2 R retuning.

## Source review

### Current ESKF Kistler path

- `OpticalVelocityMeasurement` carries sensor-plane x/y, original Header, validity and independent `use_x`/`use_y` selection.
- `OpticalVelocityObservation` rotates body velocity into sensor axes and includes angular-rate lever compensation `(omega - bg) × lever`; its Jacobian couples velocity, attitude and gyro bias. Its default variance is 0.26 `(m/s)^2` per selected axis. `DelayedReplay` applies physical/status and residual checks before the statistical Joseph/NIS update. Current Kistler `R` should not be directly compared numerically with a different filter's state-dependent innovation or effective output covariance.
- The new diagnostic derives the base_link point delta using both pre/post attitude and the IMU-to-base lever arm, then rotates that delta with the pre-update attitude to report longitudinal x and lateral y. This avoids treating map-frame `dp` as lateral motion. NDT uses the same state transition trace but reports 6D position/orientation innovation and H.

### Original EKF Converter

`ekf_converter/include/velocity_sensor_filter.hpp` implements separate three-state constant-acceleration-style Kalman filters for longitudinal and lateral Kistler velocity. State is `[v, a, j]`; the transition uses `v += a*dt + 0.5*j*dt²`, `a += j*dt`; process covariance is the integrated continuous white-jerk form scaled by `sigma_a²` with `sigma_a=1`; measurement is velocity-only with `sigma_r=0.01` (variance `1e-4`); initial covariance is identity. `get_velocity(t)` predicts from the latest sample time to requested time and resets the filter after a gap over one second.

In `ekf_converter.cpp`, publication time is the selected latest IMU Header. When filtered vx is below 1 m/s, the converter substitutes Wheel vx and forces vy to zero; otherwise it emits predicted filtered Kistler vx/vy. It also sets output covariance and source-health-dependent sentinel variance. This is an output conversion/preprocessing chain, not the same update model as ESKF's raw Header-time velocity observation. It can reduce high-frequency noise while adding prediction/model dependence and should be compared by phase and dynamics, not copied with raw ESKF R assumed independent.

### FAR-LIO

`VehicleModelHandler` constructs velocity from wheel angular speeds for the configured non-kinematic vehicle models. The SingleTrack model derives lateral velocity from steering and a kinematic side-slip angle; the Kinematic model sets lateral velocity to zero. Its configured initial covariance defaults are `[0.1, 0.1]`, with separate outlier bounds. The state-estimation node supplies input validity/status and runs the model in its periodic state-estimation sequence. This is vehicle-model-generated velocity and does not directly correspond to measured Kistler vy.

FAR-LIO's `FIR` used by `RefOrientationHandler` filters the numerical derivative of vehicle velocity for reference-orientation estimation; it is not a general raw Kistler vx/vy low-pass stage. FAR-LIO also has directional residual rejection and adaptive covariance in its update helpers. These mechanisms act within its full model/update chain; isolated reuse would change residual semantics and is not justified by source review alone.

## Validation completed

- Added a Core test proving the trace is timestamped at the observation Header, equals `atAfterEvents(Header)`, and is distinct in scope from the repropagated frontier state.
- Added transactional behavior: rollback after a later replay failure clears the optional trace.
- Release build completed with `BUILD_TESTING=ON`.
- CTest passed `test_core`, `test_adapters`, and `test_periodic_candidate` (3/3). An initial adapter-test invocation without sourcing the local overlay failed to load `libvectornav_msgs__rosidl_generator_c.so`; rerunning after sourcing `/home/ltc/flyagle/auto-eagle/install/setup.bash` and `/tmp/i8b1_install/setup.bash` passed.
- Python analyzer syntax compilation passed. No ROS, NDT, or rosbag replay was started.

## Decision

The corrected data show that the old 61.61 mm Kistler P95 was a frontier delta contaminated by delayed replay; the pure joint Kistler position update is 2.65 mm P95 across window summaries. Kistler vy contributes the lateral component; Kistler vx contributes forward correction. NDT corrections are larger per event and directly observe position, while Kistler updates arrive about 12.4× more frequently. This identifies plausible channels and their relative scales, but without an independent truth or an output/innovation coherence study it does not prove that Kistler causes trajectory roughness. V1 merits an isolated candidate study with the measured response lag and temporal correlation represented; V2 R retuning is not supported yet. Production A, `R=0.26`, NDT Seed, Deskew and Observer routes remain unchanged.

## Reproduction

The full causal trace and seed remain on the new volume. Build the offline target in Release, run A from the original seed to preserve history, then analyze its exact update CSV together with the six-mode A4 trajectory outputs:

```bash
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
colcon build --base-paths /home/ltc/flyagle/auto-eagle/src/a2rl_localization \
  --packages-select eskf_localizer --build-base /tmp/i8b1_build \
  --install-base /tmp/i8b1_install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source /tmp/i8b1_install/setup.bash
/tmp/i8b1_build/eskf_localizer/i8a3_replay \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv.seed.csv \
  /tmp/i8b1_A --duration-s=1142 --wall-timeout-s=600 \
  --windows=836:870,888:910,921.214946:941.214946,974:1000,1025:1075,1121.214946:1141.214946 \
  --modes=A
python3 research/i6_9c_loop10/i8a_periodic_fusion/analyze_i8a4.py \
  TRACE.csv SEED.csv SIX_MODE_STATES.csv SIX_MODE_DIAGNOSTICS.csv /tmp/i8b1_analysis \
  --observation-updates /tmp/i8b1_A.observation_updates.csv
python3 research/i6_9c_loop10/i8a_periodic_fusion/analyze_i8b1_converter.py \
  TRACE.csv SEED.csv /tmp/i8b1_converter.csv
```

`SIX_MODE_STATES.csv` and `SIX_MODE_DIAGNOSTICS.csv` are the decompressed A4 six-candidate outputs; they are for continuity/candidate metrics, while exact update attribution comes from the newly generated A replay trace. The two new summary CSVs in this directory contain the per-window correction and Converter spectral results; raw traces remain in the existing archive.
