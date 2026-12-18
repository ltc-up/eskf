# I8-B2: Kistler Converter preprocessing ablation

## Scope and setup

This is an isolated offline experiment. Production mode A, NDT Seed, Deskew, Observer and ROS routing were not changed. No ROS node, bag playback or NDT loop was started. The source is the I7-G full causal trace and its full 15D seed on the new volume; no bag or map was copied.

- Source trace: `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/full_event_trace.csv`
- Seed stamp: `1792252428095245774 ns`
- Windows relative to the seed: `836–870`, `888–910`, `921.214946–941.214946`, `974–1000`, `1025–1075`, `1121.214946–1141.214946 s`
- Converter: the existing three-state `[v,a,j]` filter, Header-time prediction, and prediction at each recorded IMU Header. ESKF vx/vy arbitration remains in force; Kistler vy is preserved; no Wheel semantics are changed.
- V1 experimental variances: `Rx=0.0567745`, `Ry=0.244262 (m/s)^2`, estimated from the first three windows and checked on the last three. A separate V1 control used the unchanged production `R=0.26` on both axes.

The empirical R is a correlation-inflated proxy, **not** a calibrated independent measurement covariance. It was estimated from innovations against A's prior even though the filter output is derived from Kistler samples that have already influenced ESKF history. It must not be treated as production tuning.

## Replay integrity

The full 0–1160 s causal trace was replayed from the archived seed for both modes. The A run exactly reproduced the reference: 542,364 input events; zero acceptance/fusion mismatches; maximum errors were `3.5e-13 m` position, `2.7e-13 m/s` velocity, `4.1e-14 rad` attitude, `2.3e-15` gyro bias, and `4.8e-15` accel bias. There were no wall-time timeouts. A and V1 state outputs were sampled on the same 100 Hz Header slots over all six windows.

V1 replaced raw Kistler events with the filtered velocity predicted to each actual IMU Header. The Kistler measurement Header remains recorded separately; the query age is explicit and the estimator event uses the IMU Header, matching the Converter's output time semantics. This is not a claim that the prediction is an independent observation.

## Results

Ratios below are V1/A per window, then the median across six windows:

| Metric | V1 with empirical R | V1 with production R=0.26 |
|---|---:|---:|
| Body-lateral position step P95 | 0.70 (range 0.55–0.77) | 0.70 (0.52–0.77) |
| Lateral position/velocity integration residual P95 | 0.75 (0.46–0.87) | 0.75 (0.45–0.87) |
| Map jerk norm P95 | 0.57 (0.40–0.69) | 0.56 (0.37–0.69) |
| Median per-window position offset P95 vs A | 9.7 cm | 1.8 cm |

With empirical R, the maximum V1-vs-A position, velocity, attitude and covariance differences over the full replay were `0.299 m`, `0.180 m/s`, `0.00433 rad` and `0.00205`. The smaller same-R position offset shows that the large empirical-R trajectory departure is substantially associated with its changed gain, not just the Converter dynamics. Neither relative trajectory is an absolute accuracy result: the trace has no independent truth for these windows.

The empirical-R V1 accepted all 34,388 Converter-output updates in the six windows. Its update NIS mean averaged `0.157` across windows and median NIS P95 was `0.512`; the same-R control's NIS mean was `0.065` and median P95 `0.204`. Such low NIS is evidence that the derived velocity is strongly correlated with ESKF history and/or the selected R is too large. It is not evidence of a better-calibrated filter. The empirical lateral pure-update P95 was about `0.845 mm`, versus `2.12 mm` for A; this also means less lateral correction, which could trade against recovery from a correct NDT innovation.

The recorded per-event Release replay costs in the six windows were A median/P95 `6.8/106.7 us` and V1 `4.9/75.2 us`. This is offline event-ingest cost on this machine, not a real-time deadline or end-to-end node latency measurement. The complete 1160 s trace replays completed in about 18 s wall time per candidate, without timeout.

The A-prior calibration produced held-out marginal mean NIS `0.105` for vx and `0.028` for vy. The per-window vy effective-R proxy varied roughly `0.025–0.43 (m/s)^2`, demonstrating nonstationarity and invalidating a single formal R interpretation. The R estimates are retained only to make this controlled candidate reproducible.

## Input dynamics and delay

Across windows, raw Kistler absolute sample steps had P95 around `0.87–0.88 m/s`; Converter-filtered sample-time steps were around `0.054–0.056 m/s`. This is a strong noise/jump attenuation signal, but it does not establish which part of ESKF trajectory variation is caused by Kistler alone.

For the IMU-Header prediction, Kistler source age was about `5.3 ms` P95 and `14.6–17.0 ms` maximum. A coarse cross-correlation lag estimate was `8–10 ms` from raw samples to the forecast output; sample-time filtered values gave `2–6 ms` under the same estimator. These are broadband correlation estimates, not a substitute for the prior phase-slope analysis of the filter's `0.5–5 Hz` response (about `50 ms` at the Kistler Header). Prediction to the IMU Header compensates part of that apparent lag. No timestamp was rewritten.

## Interpretation and decision

1. Converter-style preprocessing is a plausible contributor to reduced high-frequency trajectory variation: the isolated candidate reduced the lateral-step and jerk statistics in every selected window, including the control that kept A's `R=0.26`.
2. These results do not show that Kistler is the sole or dominant cause of all ESKF trajectory roughness. V1 also changes observation cadence and produces temporally correlated measurements; NIS is strongly sub-unity, and pure lateral corrections shrink.
3. Do not connect V1 to production yet. Before considering that, the candidate needs a covariance model that accounts for its temporal correlation, a correct-innovation/NDT recovery test, and an independent accuracy reference. The same-R control is the cleaner next baseline; the empirical-R run should remain diagnostic only.
4. No production A, Q/R, state dimension, measurement gate or routing was modified.

## Build and tests

Release build succeeded. `ctest --output-on-failure` passed all four registered targets: Core, Adapter, Periodic candidate, and Converter speed filter. This confirms build/test integrity, not algorithmic accuracy or production readiness.

Reproduction (from the ESKF package root, with ROS Jazzy and the project install sourced):

```bash
colcon --log-base /tmp/i8b2_log build \
  --base-paths /home/ltc/flyagle/auto-eagle/src/a2rl_localization \
  --packages-select eskf_localizer \
  --build-base /tmp/i8b2_build --install-base /tmp/i8b2_install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON

ctest --test-dir /tmp/i8b2_build/eskf_localizer --output-on-failure
```

The derived CSV/JSON artifacts and exact replay commands are archived at:
`/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8b2_kistler_ablation_2026-12-01/`.
