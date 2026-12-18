# Phase I7-B — Loop10 high-speed continuity and jump attribution

Date: 2026-11-29  
Capture: `AB4_i7b_target_0_1160_domain42`  
Bag time: 0–1160 s at 1×; one uninterrupted run after initialization; ROS domain 42  
Map: `map_1224.pcd`, SHA-256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`

## Result

The two high-speed passes through map XY (-179, 423) occurred at bag times 935.11 s and 1135.11 s in the new capture. Both are straight-line passes at about 15.0 m/s. The run had normal ESKF/NDT tracking at these times; all 800 NDT observations in the two 20 s windows were accepted. The target windows contained no reverse 10 ms steps in A100, B0, C20, or C50. They do not reproduce a large abrupt jump at this coordinate. The traces instead show small per-event corrections and a roughly 8 cm median track offset from the separately recorded production EKF. That comparison is not ground truth.

The output modes were recorded simultaneously against the same posterior. A remained the only source for NDT, Deskew, and Observer. B0, C20, and C50 were candidate outputs only. The run covered the requested full bag duration; it was not a standalone short-seek test.

## Target passes and 100 Hz comparison

| Pass | ESKF posterior time | Speed | Closest B0 position | Distance to requested point |
|---|---:|---:|---:|---:|
| 1 | 935.1098 s | 15.04 m/s | (-179.0441, 423.0496) | 0.066 m |
| 2 | 1135.3498 s | 14.94 m/s | (-179.0517, 422.9452) | 0.075 m |

Lateral absolute 10 ms displacement at the target windows:

| Output | 925–945 s P95 / max | 1125–1145 s P95 / max | Reverse samples above 1 m/s |
|---|---:|---:|---:|
| A interpolated to 100 Hz | 3.90 / 8.72 mm | 3.97 / 7.82 mm | 0 / 0 |
| B0 posterior | 4.18 / 9.39 mm | 4.12 / 9.00 mm | 0 / 0 |
| C20/0 | 2.03 / 4.61 mm | 1.99 / 3.72 mm | 0 / 0 |
| C50/0 | 1.48 / 2.91 mm | 1.60 / 2.81 mm | 0 / 0 |

At the same target windows, the P95 absolute 10 ms body-lateral-velocity change was 16.3/16.4 mm/s for B0, 9.22/9.11 mm/s for C20, and 7.20/7.24 mm/s for C50. The P95 difference between position-derived map velocity and rotated body twist was 0.587/0.584 m/s for B0, 0.299/0.298 m/s for C20, and 0.243/0.238 m/s for C50. These are consistency metrics against the filter's own twist output, not an external velocity truth.

C20 and C50 reduce lateral step magnitudes in these straight, high-speed windows. That alone does not establish better localization: candidate outputs lag the raw posterior, with full-run XY tracking-error P95 of 5.36 mm for C20 and 9.83 mm for C50 at shared 100 Hz samples. No candidate was routed to the live localization consumers.

Across all high-speed samples (speed ≥10 m/s), separated by straight/curve using absolute yaw rate 0.05 rad/s, lateral 10 ms step P95 was:

| Output | Straight | Curve |
|---|---:|---:|
| A interpolated to 100 Hz | 3.89 mm (29,817 samples) | 3.78 mm (11,451) |
| B0 posterior | 4.08 mm (29,745) | 4.01 mm (11,523) |
| C20/0 | 2.17 mm (30,119) | 2.12 mm (11,137) |
| C50/0 | 1.68 mm (30,223) | 1.62 mm (11,014) |

These are step-size statistics, not cross-track error. A smaller step can result from lag, so the smoothing ranking is not an accuracy ranking.

The raw event stream A has 541,867 messages, 82,367 repeated-header events, and no descending headers. In the target windows, the largest net displacement among updates sharing a header was 11.59 mm at 1133.9306 s (three rows; forward 11.15 mm, lateral -3.16 mm, yaw 0.000175 rad). Target-window same-header XY P95/P99 was 4.57/6.20 mm. The much larger global same-header maximum (118.27 mm) is a startup event near 4.89 s, outside the target windows. Thus repeated headers explain a display artifact class, but they do not explain a large target-coordinate jump in this capture.

Raw A also contains 48 and 43 small reverse signed steps in the two target windows, totaling 0.116 m and 0.108 m respectively across 20 s. The fixed-rate outputs have none. The event stream is roughly 393–398 Hz with irregular intervals and repeated headers, so these raw signed steps are not directly comparable to a 100 Hz displacement metric; they should not by themselves be interpreted as physical vehicle reverse motion.

## Event-level attribution

The recorded event trace compares the state at the committed filter frontier before and after each event. Delayed observations include repropagation, so their deltas are not an isolated instantaneous measurement innovation.

| Source, combined target windows | Events | Accepted | Delayed | Absolute forward frontier change P50 / P95 / P99 / max | Absolute lateral frontier change P50 / P95 / P99 / max |
|---|---:|---:|---:|---:|---:|
| IMU propagation | 7,998 | — | 86 | 45.07 / 75.02 / 84.45 / 90.36 mm | 0.220 / 0.638 / 0.786 / 1.142 mm |
| Kistler | 9,954 | 9,954 | 2,004 | 24.21 / 63.41 / 70.99 / 76.98 mm | 0.662 / 1.862 / 2.325 / 3.896 mm |
| NDT LiDAR | 800 | 800 | 800 | 1.450 / 4.314 / 6.143 / 10.966 mm | 2.221 / 4.889 / 5.633 / 5.872 mm |

The IMU forward frontier change is expected travel between IMU event frontiers, not a position correction. Likewise, Kistler's all-event forward delta includes ordinary travel; for delayed Kistler replay alone, absolute forward P50/P95/P99/max is 0.787/2.328/3.037/3.517 mm and lateral is 0.676/1.921/2.419/3.238 mm. NDT provides the largest measured lateral event corrections in these windows, but each is millimetric; the largest was 5.872 mm at 1125.1839 s (accepted, NIS 4.84, 52.7 ms frontier age, 25 replayed events). The trace's yaw-only lever-arm estimate has lateral max 0.544 mm for Kistler and 0.789 mm for NDT. This estimate is approximate: the trace omits roll/pitch and delayed yaw alignment is interpolated, so it cannot support an exact lever-arm decomposition. The available evidence does not attribute a large XY jump at the requested location to any one observation source.

The looped path in the local plot shows the candidate streams tracking close to the ESKF posterior, with the recorded old production EKF displaced by about 0.08 m at the passes. This is a comparison between runs, not an accuracy ranking.

![Target point local trajectory comparison, 3 m by 3 m](</media/ltc/新加卷/autoeagle/eskf_data/archive/auto-eagle-embedded-eskf-20261218/research/i6_9c_loop10/runs/AB4_i7b_target_0_1160_domain42/analysis/target_local_xy_zoom3m.png>)

![Lateral 10 ms output steps around both target passes](</media/ltc/新加卷/autoeagle/eskf_data/archive/auto-eagle-embedded-eskf-20261218/research/i6_9c_loop10/runs/AB4_i7b_target_0_1160_domain42/analysis/target_lateral_steps.png>)

## Bosch gap and Deskew coverage

An MCAP record audit confirms a Bosch IMU gap from 219.327 s to 222.557 s (3.229 s). Raw VectorNav remained present through that interval: its maximum record-time gap from 210–230 s was 17.0 ms; the `/sensor/vectornav/imu_raw` and `/sensor/vectornav/imu` maxima were 21.4 ms. The three raw LiDAR streams had maximum record gaps of 67.6–71.6 ms. Therefore the interruption originates in the Bosch source data, rather than a simultaneous VectorNav/LiDAR bag gap.

ESKF switched Bosch→VectorNav and later VectorNav→Bosch; its frontier was fresh and NDT remained fused as the switch began. However, `lidar_pose_estimation` independently subscribes to Bosch, and rejects an IMU interval over 100 ms by resetting its LPF and skipping the sample. Its deskew pose output consequently stops while Bosch is absent. `lidar_deskew` then queues scans for missing pose coverage and drops the oldest scans. This direct subscription and timeout path explains the coverage loss; the ESKF's backup IMU selection does not feed this separate Deskew pose producer. The run logged 119 oldest-scan drops and one `IMU dt timeout`. This is a pre-existing input coupling, not candidate-output CPU load.

Source confirmation: `lidar_deskew/src/lidar_pose_estimation.cpp` subscribes directly to `/sensor/bosch/imu` at line 119 and skips/reset-LPF for `dt > 0.1` at lines 169–172; `lidar_deskew/src/lidar_deskew.cpp` drops the oldest queued scan when pose coverage has not arrived at line 298.

Process CPU samples (pidstat, 1 s sampling; percent of one logical CPU) were: ESKF P50/P95/max 10/12/14%; Deskew 12/15/24%; lidar pose 3/4/6%. The component container, which hosts multiple NDT components, measured 288/482/644% (P50/P95/max), or about 2.9/4.8/6.4 logical cores. Summing sampled process CPU over the 32-logical-CPU host gives P50/P95/max 502/668/926% (about 15.7/20.9/28.9% of nominal host capacity), with no evidence of host-wide saturation at the Bosch gap. Deskew logged 23,072 timing samples: total processing P50/P95/P99/max 3.38/6.33/7.39/160.67 ms. The isolated maximum is a tail event, but there is no evidence it caused the 3.229 s Bosch data gap. The gap predates Deskew's pose-coverage reaction.

## Recommendation and limits

For an isolated smooth-output candidate, C20 is the more conservative choice: it halves target-window lateral step P95 against B0 while keeping full-run same-time XY tracking-error P95 to 5.36 mm. C50 smooths further, but doubles that posterior tracking-error P95 to 9.83 mm. This recommendation is only for the next isolated evaluation. A/B0/C20/C50 did not alter production routing, and this capture does not demonstrate improved accuracy, prove that smoothing resolves the user's screenshot, or qualify either candidate for production. The recorded original EKF is a reference trajectory, not independent truth.

The full run did not reproduce a large jump at map XY (-179,423); it establishes that the point was crossed at speed in stable NDT tracking and bounds the measured updates there. Resolving the screenshot anomaly further requires matching the exact screenshot time or another recorded pass where the large jump occurs. The Bosch-only Deskew dependency is a separate, directly evidenced reliability issue; it was not modified in this phase.

## Code and build gate

The production ESKF gains an opt-in event-frontier trace and the `AB4` research output mode used to publish A/B0/C20/C50 side by side. The normal A output path remains the only path connected to NDT, Deskew, and Observer. No filter equations, Q/R, gates, velocity arbitration, GNSS settings, or formal output routing were changed. The analyzer, recorder allowlist, and runner were updated for this one-pass capture. No production defect was changed in this analysis phase.

Release build passed on 2026-11-29; existing `test_core` and `test_adapters` both passed. `bash -n` and Python bytecode syntax checks passed for the updated runner/analyzer/recorder.

## Reproduction and artifacts

The run directory contains exact configs, environment, logs, event trace, four output traces, ROS telemetry, and the completion marker. `analyze_i7b.py` generates JSON/CSV metrics and figures. `original_ekf_target.csv` contains only the recorded production EKF rows in the two target windows; the original sensor dump, bag, and map are not included. The source gap audit and CPU/Deskew timing summary are in `i7b_runtime_audit.json`. Run metadata and map/config hashes are in `run_environment.txt`.
