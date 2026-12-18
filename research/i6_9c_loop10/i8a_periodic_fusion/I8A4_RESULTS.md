# I8-A4: real-motion periodic-fusion comparison

Date: 2026-11-30. This is an offline replay of the archived Loop10 causal trace. No ROS, NDT, bag, or map playback was run in this phase.

## Dataset and method

The source is I7-G `full_run_0_1160_A/full_event_trace.csv` plus its full 15D seed and covariance. The trace contains the original event payloads and order, held IMU, and delayed-replay history needed to start at the initial seed and propagate continuously. The seed Header is `1792252428095245774 ns`. The source run used `use_gnss=0`, so it contains no continuous GNSS update stream suitable as independent truth. The exact map and bag are referenced by the archived I7-G environment record; neither was copied.

Six windows were evaluated on a common 100 Hz epoch-aligned grid, with complete 3D base_link pose and twist. Window times below are seconds after seed; bag time is seed-relative time plus `3.785053931 s`.

| Seed-relative seconds | Bag seconds | Duration / context |
|---|---:|---|
| 836–870 | 839.785–873.785 | high-speed straight and turns |
| 888–910 | 891.785–913.785 | continuous turns |
| 921.214946–941.214946 | 925–945 | original EKF reference available |
| 974–1000 | 977.785–1003.785 | turns and acceleration |
| 1025–1075 | 1028.785–1078.785 | mixed high-speed and turn sections |
| 1121.214946–1141.214946 | 1125–1145 | original EKF reference available |

The filter was propagated continuously from the real initial seed to seed-relative 1142 s (about bag time 1145 s). The interval total is 172 s; there was no state-only or high-speed cold start. All six modes were run from the same seed and event trace. A was first checked over the entire run, then checked again in the six-mode execution. Its acceptance and fused flags matched exactly; across 535,698 causal rows, max state errors were `3.5e-13 m` position, `2.7e-13 m/s` velocity, `4.1e-14 rad` attitude, `2.3e-15 rad/s` gyro bias and `4.8e-15 m/s²` accel bias. 22,748 covariance snapshots agreed to `1.8e-15` maximum absolute element error. These numbers validate replay reproducibility, not the other candidates' accuracy.

Candidates: production event A, F5, periodic compensated single-use, FAR-reference repeated, bounded-information repeated, and bounded-information plus raw-Header high-frequency speed. F5 and all periodic candidates used the same A inputs and 10 ms schedule. Periodic candidate outputs are isolated: they did not feed NDT, Deskew, Observer, or the production A path.

## Main comparison

The table gives the median of the six per-window P95 values. It is descriptive, not a pooled percentile. Lateral step is the absolute base_link lateral displacement per 10 ms slot. Position/velocity residual compares base_link position difference with integrated reported velocity. XY offset is candidate-to-A and is not truth error.

| Candidate | Lateral step P95 (mm) | Lateral position/velocity residual P95 (mm) | Map jerk P95 (m/s³) | State age P95 (ms) | XY offset from A P95 (m) |
|---|---:|---:|---:|---:|---:|
| A | 4.10 | 4.29 | 232.2 | 3.45 | 0 |
| F5 | 3.71 | 3.72 | 219.9 | 3.45 | 0.003 |
| periodic single | 6.40 | 6.77 | 241.4 | 4.87 | 0.150 |
| FAR-reference repeated | 4.98 | 5.15 | 207.1 | 4.87 | 0.161 |
| bounded-information repeated | 6.33 | 6.49 | 235.0 | 4.87 | 0.149 |
| bounded repeated + raw speed | 3.97 | 4.09 | 222.4 | 4.87 | 0.055 |
| FAR-LIO Kinematic reference | 2.22 | 2.03 | 80.0 | unavailable | 0.188 |
| Original production EKF reference | 0.52 | 0.52 | 397.2 | unavailable | 0.233 |

F5 had a small, consistent improvement against A in lateral steps and velocity integration residual, with only millimetre-scale XY divergence over the sampled windows. The three periodic position candidates did not improve those metrics overall. Periodic single and bounded repetition increased lateral steps and residuals; FAR-reference repetition reduced jerk but still had larger lateral steps and appreciable XY drift relative to A. Adding raw Header speeds brought the bounded candidate near A on these metrics, but did not beat F5, and incurs late-event rebuild refusals described below. No candidate can be called more accurate from this comparison.

The original EKF is an engineering reference, not ground truth. It is present only in two source windows (925–945 and 1125–1145 bag seconds), with 2,000 source rows in each. Its substantially smaller lateral increments do not establish better position accuracy; its jerk metric is higher, and its trajectory differs from A by about 0.23–0.25 m P95 in XY over those windows. The full FAR-LIO Kinematic trajectory is also an independent reference, not truth. Its lower lateral-step and jerk metrics come with about 0.15–0.24 m window-level XY offset from A, WARN status in all evaluated samples, NDT age P95 around 101 ms, and no per-sample state-age field. Its output cannot be ranked on accuracy or freshness here.

There is no quality-screened independent GNSS/INS reference in the I7-G trace: continuous GNSS fusion was disabled and this export does not contain a truth-grade aligned reference stream. Absolute XY/lateral accuracy is therefore **not determinable** in this experiment. Candidate-to-A distances are only relative divergence.

## Fusion, corrections, and latency

In the six windows, A fused all 3,438 LiDAR observations; the one LiDAR NIS rejection in the full seed-to-1142 s replay was outside these windows. The event trace reports valid Kistler vx/vy throughout. Speed is about 14.4–15.5 m/s; the absolute Kistler vy P95 ranges by window from about 0.60 to 1.59 m/s, so the windows include meaningful lateral dynamics. LiDAR Header age P95 is about 61–65 ms; Kistler age P95 is about 1.1 ms.

The periodic runners attempted 135,815 updates for single-use, 227,160 for FAR-reference repetition, 226,990 for bounded repetition, and 113,923 for bounded-plus-raw-speed; accepted counts were one lower in single-use, bounded, and raw-speed. The extra submissions are repeated virtual LiDAR use, not new independent physical observations. Across the sampled windows, repeated policies generally used each physical LiDAR observation 1–6 times (rare tail to 11); single-use used it once. This is the expected correlated-information risk, even though the policies bound or adapt update weight.

Periodic NDT update time was roughly 56 ms median and 66 ms P95 after the original Header for single-use; repeated policies' final use was roughly 96 ms median and 106 ms P95. This final-use interval is not the same as physical state age: it includes scheduled reuse after the first update. The age of the 100 Hz output state was 4.9 ms P95 for periodic candidates versus 3.5 ms for A/F5 in these offline snapshots. These are replay state ages, not ROS wall-clock publication or compute latency.

F5 completed its staged LiDAR correction at about 94–98 ms median and 104–108 ms P95 from the physical Header in most windows. This is gradual correction absorption; it must not be confused with the 61–65 ms LiDAR observation age or replay compute time. Replay total update compute over the complete seed-to-1142 s run was 17.94 s for F5; periodic tick compute totals were 2.87 s single-use, 4.55 s FAR-reference, 4.51 s bounded, and 3.16 s bounded-plus-raw-speed. These figures are accumulated offline CPU time for that replay implementation, not real-time execution latency or a target-hardware benchmark.

**Correction to the original interpretation (I8-B1 audit):** the A4 `correction_15` values were computed as `current()` immediately before event submission versus `current()` after `DelayedReplay::ingest()`. For delayed observations this is a *frontier-state delta across insertion and suffix replay*, not the measurement-only update at the observation Header. It can include both the historical Joseph update and repropagation of later events. The matching before/after diagonal-P values have the same scope. Thus the table below must not be used to infer pure Kistler/NDT position correction, Kalman-gain coupling, or measurement-only covariance contraction. The reported Kistler position P95 of 61.61 mm and LiDAR position P95 of 11.59 mm are withdrawn as pure observation corrections; their numerical values remain only as legacy frontier-delta summaries until the original trace is reprocessed.

The A4 outputs do not contain the exact pre/post state at each inserted measurement Header. I8-B1 adds an optional audit trace at the Joseph update itself, recording the aligned state, full P, H, innovation, R and S. A new replay is required to regenerate measurement-only distributions. The archived causal event trace and 15D seed were unavailable in the mounted research volume during this audit, so no replacement real-data percentiles are claimed here.

The existing periodic `share`/virtual rows remain candidate-level frontier effects and do not supply independent physical-measurement corrections. The periodic candidate's synthetic repeated updates also cannot be interpreted as independent sensor evidence. IMU propagation is excluded from the new exact-time trace, but delayed suffix replay is recorded separately via frontier before/after and replayed-snapshot count.

For historical reference only, the following are medians of the six windows' per-window P95 **frontier-delta** norms (and median per-submit diagonal covariance changes). They do not quantify measurement-only coupling, independent observations, or accuracy:

| Mode / submit (legacy frontier delta, not pure update) | Δp P95 (m) | Δv P95 (m/s) | Δattitude P95 (rad) | Δbg P95 (rad/s) | Δba P95 (m/s²) | Mean Δdiag P (position / velocity / attitude) |
|---|---:|---:|---:|---:|---:|---|
| A Kistler | 0.06161 | 0.01168 | 0.000523 | 4.10e-6 | 8.50e-5 | +1.59e-5 / −7.58e-6 / +3.00e-8 |
| A LiDAR | 0.01159 | 0.00882 | 0.000738 | 1.46e-5 | 8.03e-5 | −5.22e-4 / −2.28e-4 / −1.13e-6 |
| F5 LiDAR (per share) | 0.00239 | 0.00176 | 0.000149 | 2.93e-6 | 1.63e-5 | −1.07e-4 / −4.58e-5 / −2.26e-7 |
| periodic single LiDAR | 0.01644 | 0.01045 | 0.000671 | 1.31e-5 | 9.12e-5 | −7.70e-4 / −2.72e-4 / −1.18e-6 |
| bounded repeated LiDAR | 0.00600 | 0.00374 | 0.000253 | 4.91e-6 | 3.21e-5 | −1.71e-4 / −5.49e-5 / −2.32e-7 |
| bounded + raw speed LiDAR | 0.00460 | 0.00293 | 0.000249 | 4.85e-6 | 2.76e-5 | −1.42e-4 / −4.69e-5 / −2.19e-7 |

The P diagonal columns and vectors compare the current frontier before and after each submitted event, including delayed suffix replay. They do not establish that a Kistler update itself moves position, attitude, or bias through covariance coupling. That requires the exact-header trace described above.

### Raw-Header velocity late submissions

For bounded-plus-raw-speed, 807 of 42,857 Kistler samples in the six windows were refused (1.88% overall); exact per-window counts are in `velocity_refusal_summary.csv`. Kistler refusals were 301/8,457 (3.56%, max run 4 or 11.9 ms) in 836–870 s; 52/5,465 (0.95%, max 3 or 7.7 ms) in 888–910 s; 209/4,975 (4.20%, max 3 or 8.1 ms) in the first EKF-reference window; 73/6,487 (1.13%, max 3 or 8.3 ms) in 974–1000 s; 121/12,494 (0.97%, max 3 or 8.0 ms) in 1025–1075 s; and 51/4,979 (1.02%, max 3 or 8.5 ms) in the second EKF-reference window. Every rejection was `VIRTUAL_HISTORY_REBUILD_REQUIRED`; timestamps were not moved. No Wheel events occur in these high-speed windows, so this does not quantify Wheel's refusal rate. F5's raw-Header Kistler path accepted all attempted samples in these windows. The periodic summary's 6,469 raw-speed refusals and 6,470 cache drops are whole-run totals and include events outside the selected high-speed windows.

This confirms a real unresolved limitation: after periodic virtual updates advance the history, some late physical speed observations require history reconstruction. The candidate currently reports these submissions instead of silently retiming or applying them to a later state. It is not a viable production path without solving that consistency problem.

## Reproduction and validation

The inputs and outputs are not copied here. I7-G causal source, I7-I FAR-LIO output, and the two original-EKF reference windows remain at their original archive locations. The scripts are in this package under `research/i6_9c_loop10/i8a_periodic_fusion/`.

```bash
# Release replay binary (built from the formal package)
/tmp/i8a4_build/eskf_localizer/i8a3_replay \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv.seed.csv \
  /tmp/i8a4_six_modes_1145 \
  --duration-s=1142 --wall-timeout-s=3600 \
  --windows=836:870,888:910,921.214946:941.214946,974:1000,1025:1075,1121.214946:1141.214946 \
  --modes=A,F5,periodic_single,periodic_far_reference,periodic_bounded,periodic_bounded_raw_hf_speed

python3 research/i6_9c_loop10/i8a_periodic_fusion/analyze_i8a4.py \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv \
  /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv.seed.csv \
  /tmp/i8a4_six_modes_1145.states.csv /tmp/i8a4_six_modes_1145.diagnostics.csv \
  /tmp/i8a4_analysis_1145 \
  --far-csv /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7i_far_lio_2026-11-30/i7i_far_full.csv \
  --original-ekf-csv /media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i1_eskf/acceptance_2026-11-28/i7b_loop10_2026-11-29/run/original_ekf_target.csv \
  --bag-start-ns 1792252424310191843
```

The Release build and Core/Adapter/Periodic CTest targets were already green on this source base; all three targets passed, including 21 Periodic cases. This phase did not re-run ROS, bag playback, or NDT. The replay and analyzer completed without wall-timeout; the analyzer asserts identical 100 Hz slots for every compared mode. A's full-interval reconstruction check passed as reported above.

## Decision

**No periodic fusion candidate is justified for production retention by this evidence.** F5 has a modest relative continuity benefit and negligible relative XY drift, but its staged correction requires approximately 100 ms to finish. Periodic LiDAR reuse did not improve the position/velocity continuity measures versus A overall and can create material trajectory divergence. Raw high-frequency speed helps the bounded candidate approach A, but some late samples are refused because the virtual-history rebuild is missing. Keep production A unchanged; retain the existing candidates as research code until a separate, mathematically consistent late-observation/history design is validated.

For a later 9D/12D/15D state study, first quantify how the lateral velocity state and attitude-to-velocity/position cross-covariance respond to measured Kistler vy and LiDAR updates. Then test whether gyro/accelerometer bias-state coupling materially affects the evaluated windows. Keep model comparisons on the same continuous seed/history and preserve full covariance diagnostics; do not remove states based on smoothness-only metrics. Before model-dimension conclusions, resolve the raw-Header velocity candidate's replay-history limitation if that candidate is to remain in the comparison set.
