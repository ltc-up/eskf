# SIM-1 full-bag baseline comparison

Date: 2026-12-08. Research checkout: `6dca879025076751fc5ddc8cb7f71cafbbb419e6` (`codex/i10p3-state-information`). This is one simulator run per estimator, not production qualification.

## Runs and contract

Both runs used the SIM-0 MCAP from bag start to EOF, one rosbag player at rate 1, one manual initial pose and one activation, no `global_init`, and no GT input after initialization. They used the same CPU `ndt_omp` front end, map, fused-cloud path, NDT YAML hash, fusion YAML hash and initial pose. The back ends retained their native IMU/velocity/fusion contracts. This is therefore a system-level comparison, not a controlled attribution to state dimension alone. No CUDA-NDT or GICP was used.

Map: `yas_north_0911.pcd`, SHA-256 `7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054`. The run manifests preserve the bag, config hashes, initial pose, and topic lists. The GT evaluator used the fixed NED-position-to-ENU rotation, the full fixed SO(3) quaternion basis conversion established against recorded TF, and the `local_origin` to `base_link` lever arm. It did not fit a transform to either estimated trajectory. GT was interpolated at output Header times with quaternion SLERP. The 47,203 GT samples span 472.02 s; maximum adjacent GT interval was 14.48 ms and no gap exceeded 30 ms, so no scored output required interpolation across a large gap.

The fused cloud was produced by the SIM-only C++ `lidar_fusion_undistorition` path with scan deskew disabled; no per-point time was synthesized. ESKF startup logged that static LiDAR TF was unavailable to the node and used the explicit simulation YAML fallback, whose extrinsics were previously checked against recorded TF. This fallback is recorded as a run condition.

## Full-run results

Absolute errors are against the independent simulator GT at the `base_link` reference point. Position/tangent metrics are in metres; attitude errors are SO(3) relative rotation decomposed to absolute roll/pitch/yaw components. P95 is descriptive for this one trajectory.

| Metric | Production EKF + NDT-OMP | 15D ESKF + NDT-OMP |
|---|---:|---:|
| Valid output / GT time coverage | 46,438 / 98.38% | 46,423 / 98.36% |
| XY RMSE / P50 / P95 / max (m) | 0.693 / 0.305 / 1.964 / 2.536 | 0.321 / 0.278 / 0.495 / 0.557 |
| Longitudinal abs P50 / P95 / max (m) | 0.234 / 1.884 / 2.525 | 0.254 / 0.479 / 0.538 |
| Lateral abs P50 / P95 / max (m) | 0.116 / 0.679 / 1.905 | 0.114 / 0.274 / 0.395 |
| Roll abs P50 / P95 / max (deg) | 0.189 / 0.832 / 2.759 | 0.086 / 0.362 / 0.508 |
| Pitch abs P50 / P95 / max (deg) | 0.266 / 0.919 / 2.362 | 0.135 / 0.524 / 0.773 |
| Yaw abs P50 / P95 / max (deg) | 0.078 / 0.659 / 1.258 | 0.078 / 0.278 / 0.387 |

GT maximum speed was 55.56 m/s (200.03 km/h). On the common GT-defined high-speed bend mask (`speed >= 25 m/s`, curvature `>= 0.005 1/m`), the EKF had 7,761 samples / 77.23 s and ESKF 7,760 / 77.22 s:

| High-speed bend metric | Production EKF | ESKF |
|---|---:|---:|
| XY P95 / max (m) | 1.098 / 2.259 | 0.463 / 0.510 |
| Lateral abs P95 / max (m) | 1.012 / 1.414 | 0.345 / 0.395 |
| Yaw abs P95 / max (deg) | 0.795 / 0.940 | 0.294 / 0.349 |

GT speed-bin sample counts (approximately 100 Hz) were: 0–1 m/s 5,257; 1–10 3,599; 10–20 4,507; 20–25 3,287; 25–30 5,149; 30–40 7,112; 40–50 15,827; and at least 50 m/s 2,465.

## Matching and runtime evidence

The ESKF run recorded 4,597 NDT-OMP frames; all were marked valid, successful, converged, and `OPTIMIZER_CONVERGED`, with zero queue drops. The EKF run recorded 4,588 frames with the same status on every recorded frame and zero queue drops. ESKF event diagnostics contain 4,597/4,597 accepted and fused LiDAR events. This establishes the recorded match/acceptance behavior, not independent per-frame match correctness.

| NDT-OMP alignment time | Production EKF run | ESKF run |
|---|---:|---:|
| P50 / P95 / P99 (ms) | 7.46 / 37.33 / 53.83 | 5.75 / 26.61 / 39.52 |
| Maximum (ms) | 84.04 | 53.14 |

The nominal 20 Hz period is 50 ms. ESKF alignment P99 (39.52 ms) is below that period; production EKF alignment P99 (53.83 ms) is above it. Both maximum alignment times exceed 50 ms (53.14 ms ESKF; 84.04 ms EKF), although no input queue drops were recorded. These are alignment calculations under the 10 Hz simulator input, not complete localization end-to-end latency and not evidence of real-car 20 Hz timing. The recorded processing interval has a roughly 100 ms median, as expected for this simulator LiDAR. Both runs were single trials and share a host; runtime differences are descriptive and cannot be attributed to the back end alone.

## Conclusion and evidence limits

On this SIM-0 run, ESKF+NDT-OMP had substantially lower absolute trajectory tails than production EKF+NDT-OMP, including the high-speed bend mask, while output coverage and match acceptance were comparable. This is the first direct absolute-GT evidence favoring the ESKF system configuration in this simulator dataset. It does not prove the 15D state model alone caused the gain: IMU source handling and estimator-specific velocity/fusion contracts differ. It also does not establish real-car accuracy, repeatability, or production readiness. The next useful check is a repeat under identical resource scheduling, followed by event-level error attribution using the already recorded ESKF state/event data; do not retune Q/R/P based on this single run.

## Reproduction and artifacts

Reproduce the two full runs with the checked-in SIM-1 launch/configuration and `research/sim1/run_compare.py`, selecting `ndt_omp` and backend `eskf` or `ekf`, `--rate 1`, then score with `research/sim1/evaluate_core.py`. Use the same SIM-0 bag and map hashes recorded above. The scorer rejects GT interpolation intervals over 30 ms and reports RMSE and percentile metrics.

Full MCAPs, manifests, configs, profiler CSVs, ESKF states/events, logs and per-run `core_metrics.json` are on the external volume:

- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/ekf_ndt_omp_full2/`

No source bag, map, MCAP or large build output is committed to Git. No production underlay files were modified in this SIM-1 run.
