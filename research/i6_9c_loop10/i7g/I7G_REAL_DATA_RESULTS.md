# I7-G real-data validation (2026-11-30)

> **I7-H correction:** the original trajectory analyzer selected the `F_*`
> columns even for the row labelled A, evaluated IMU-origin positions, and read
> the replay CSV after default six-digit formatting. Repository commit
> `bfe4023` also omitted required `ReplayCandidate` declarations and
> implementations. The causal capture remains valid, but the continuity values
> in this historical report are superseded by
> `../i7h/I7H_METRICS_AND_VELOCITY_AUDIT.md`. Corrected A `base_link` lateral
> step P95 is 3.286 mm; F2/F3/F5 are 3.079/3.022/2.979 mm.

## Corrected experiment and verdict

The earlier 25 s cold-start slice at bag offset 920 s is superseded. It did not establish a valid initialized 15D tracking state and its all-gated LiDAR result is not used to judge F2/F3/F5.

The corrected baseline is one continuous A-mode ESKF/NDT run from bag offset 0 to 1160 s. It used the normal global initialization and activation path, with `map_1224.pcd`, the frozen Loop10 NDT/Deskew/global-init configuration, ROS domain 42, and rate 1 playback. Initialization completed from live input at about 4 s; the recorded seed is at `1792252428095245774 ns` with position `(1.93048, -131.38292, -1.51300) m`, measured zero velocity and full 15×15 covariance. The trigger service enabled publication after initialization. No state or pose was injected and no physical gate was changed.

**Decision:** the capture is a valid reusable causal baseline. Keep production A and raw velocity inputs. F2/F3/F5 are now qualified for shadow comparison on this baseline, but are not production-selected: F5 improves lateral step statistics most, while F3 gives a smaller, lower-cost correction. The historical Converter filter strongly reduces sample-to-sample velocity steps but also differs substantially from the raw samples; its temporally correlated outputs were therefore not fused as independent ESKF observations.

## Capture integrity and runtime behavior

The full-run artifact directory is:

`/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/`

It contains the exact bag command and environment/config/map hashes, 15D seed plus covariance and input-manager state, a 542,364-row causally ordered event trace, per-LiDAR state covariance snapshots, 1 Hz full-state/covariance/manager checkpoints, and compressed runtime telemetry. The rosbag and map were not copied. The bag is 1449.567 s; this capture covers the requested 0–1160 s interval.

- The A event replay reproduced all 542,364 committed events. Accepted and fused-update flags both had zero mismatches; maximum position, velocity and attitude reconstruction errors were `3.5e-13 m`, `2.7e-13 m/s`, and `4.0e-14 rad`.
- The filter was `TRACKING` at 1,091 valid checkpoints and `DEGRADED` at two checkpoints (about 2.2 s around the Bosch/VectorNav handoff). IMU selection changed Bosch → VectorNav → Bosch at about 219.7–222.9 s. Publication remained enabled. There was no sustained LOST interval.
- NDT published 23,033 poses through the run. ESKF history accepted all 23,033; 23,032 updated the state and one was rejected by the existing NIS gate. No `TARGET_TOO_SMALL` or `local cloud is empty` errors were found.
- The causal trace contains 230,841 IMU, 95,207 Wheel, 193,283 Kistler and 23,033 LiDAR events. GNSS continuous fusion was disabled by the frozen production setting (`use_gnss=0`). No pending observation was present at the periodic checkpoints.
- Header-to-frontier age was LiDAR P50/P95/P99/max `56.5/67.9/73.9/193.8 ms`; Kistler P50/P95/P99/max `0/1.11/3.82/15.13 ms`. The event trace records A's replayed-event count, not per-event production CPU duration. `pidstat` reported average ESKF process CPU of 12.01% over this run; RSS and allocation counts were not recorded.

The run environment and frozen input hashes are in `run_environment.txt`. Map SHA-256 is `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`.

## A/F2/F3/F5 fixed-input comparison

The shadow replay fed every captured IMU, Wheel, Kistler and LiDAR event in its original causal order and Header time. A is a strict reconstruction check; all event outcomes and states matched the capture to numerical precision. F split an accepted physical LiDAR observation into equal-information shares at its original Header, gated the physical observation once, and deterministically replayed the bounded 500 ms suffix. The actual A/NDT route was unchanged.

At 100 Hz sampling from the same real timeline (115,621 samples), horizontal step P95 remained effectively unchanged (`151.833 mm` A; `151.789 mm` F5). The lateral component improved modestly but consistently:

| Candidate | Overall lateral step P95 | P99 | Max | Straight >10 m/s P95 | Turn >10 m/s P95 | F−A position P95 / max |
|---|---:|---:|---:|---:|---:|---:|
| A | 3.880 mm | 6.048 mm | 97.630 mm | 3.784 mm | 5.962 mm | 0 / 0 mm |
| F2 | 3.642 mm | 5.752 mm | 84.692 mm | 3.461 mm | 5.925 mm | 1.12 / 17.7 mm |
| F3 | 3.562 mm | 5.616 mm | 74.309 mm | 3.309 mm | 5.865 mm | 1.89 / 31.1 mm |
| F5 | 3.503 mm | 5.545 mm | 59.454 mm | 3.176 mm | 5.781 mm | 2.24 / 49.8 mm |

The speed/turn bins use `speed > 10 m/s`, straight `|yaw rate| < 0.03 rad/s`, and turn `|yaw rate| > 0.08 rad/s`; they contain 26,394 and 9,289 samples respectively. In those bins F5 reduces lateral P95 by about 16.1% on straights and 3.0% in turns; F3 reduces it by about 12.5% and 1.6%. The full XY step P95 barely changes, so this is a lateral-component improvement rather than a broad reduction in vehicle motion.

A and each F variant kept the same 23,032 accepted / one NIS-gated LiDAR decisions. F2/F3/F5 released 46,063 / 69,094 / 115,156 shares. Endpoint position differences from A were 1.51 / 2.02 / 2.43 mm; velocity differences were 0.665 / 0.895 / 1.082 mm/s. The maximum sampled F5 position offset was 49.8 mm, so the reduced lateral step does not imply zero correction lag.

Per-share deterministic suffix-replay P50/P95/P99/max was `0.120/0.147/0.162/0.581 ms` for F2, `0.130/0.168/0.182/1.187 ms` for F3, and `0.154/0.210/0.229/0.980 ms` for F5. Total replay CPU time across the run was 5.56/9.09/17.84 s. These are isolated shadow-candidate measurements, not a direct measurement of production A's callback latency. F3 is the best next closed-loop candidate if the modest lateral improvement is pursued; F5's extra gain comes with larger transient offset and roughly twice F3's replay cost. Neither candidate is routed to NDT Seed, Deskew, Observer or formal Odometry.

## Historical Converter velocity preprocessing

The original three-state constant-acceleration filter (`sigma_a=1`, `sigma_r=0.01`, 1 s gap reset) was replayed over 193,283 captured valid Kistler inputs. Raw absolute sample-step P95 was `0.660 m/s` on both axes; Converter-style output step P95 was `0.0489 m/s` vx and `0.0466 m/s` vy, about a 93% reduction. However, raw-to-filter output absolute difference P95 was `0.506/0.493 m/s` (vx/vy), demonstrating substantial lag/tracking difference at sample time. ESKF arbitration selected the Kistler x/y axes for nearly all samples.

This is an input preprocessing comparison, not an ESKF fused-state accuracy result. The filtered sequence carries temporal correlation and the old scalar converter covariance does not represent its state covariance. It was not repeatedly inserted as independent raw ESKF observations. Keep raw measurements until a covariance- and correlation-consistent measurement model is designed and independently validated.

## Reproduction artifacts and remaining limits

- `full_event_trace.csv`, `full_event_trace.csv.seed.csv`, `full_event_trace.csv.covariance.csv`, and `checkpoints.csv` preserve the full causal data baseline.
- `f2_f3_f5_replay_metrics.csv` and `f2_f3_f5_trajectory_100hz.csv` contain the candidate results and synchronized trajectories.
- `capture_health_summary.csv`, `capture_event_summary.csv`, `converter_velocity_summary.csv`, and `trajectory_100hz_summary.csv` are generated by `analyze_full_capture.py`.
- The isolated candidate's bounded-history pruning was corrected to floor arbitrary time cutoffs to the latest committed checkpoint and discard factors already absorbed into that checkpoint. The existing Release candidate test passed afterward (`accepted=11`, E/F endpoint difference `1.74e-4`).
- The capture instrumentation was removed and checked against its pre-run backups. A fresh Release build of the restored production package passed; CTest passed 26 Core and 10 Adapter tests. The isolated full-capture replay target also built in Release, and the analysis script passed `py_compile`.

No independent ground truth was available; results describe continuity and replay behavior only, not absolute localization accuracy. This was one Loop10 0–1160 s bag run, not a full 1449.567 s bag pass, not a Loop44 run, and not hardware validation. F/Converter candidates remain offline shadow analyses.
