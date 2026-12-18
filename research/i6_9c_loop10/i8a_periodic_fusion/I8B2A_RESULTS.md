# I8-B2a: Converter Speed Filter and Time Alignment Ablation

Date: 2026-12-02
Source baseline: external ESKF `3ef460b` plus the I8-B2a changes in this commit.
Data: I7-G `full_event_trace.csv` and its 15D seed under `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i7g_real_fusion_2026-11-30/full_run_0_1160_A/`. No bag or map was copied.

## Scope and method

The five offline candidates replayed the same 537,101-row causal trace from the archived full 15D seed, with a 500 ms `DelayedReplay` horizon and the same six relative-time windows (836–870, 888–910, 921.214946–941.214946, 974–1000, 1025–1075, and 1121.214946–1141.214946 s). Output states are compared at identical 100 Hz slots and converted to the same `base_link` reference point. A uses original velocity measurements and physical Headers. Candidate velocity events use fixed `R=0.26`, matching A, so this is a controlled input/temporal ablation rather than a covariance retuning.

- **A:** raw Kistler, each original Header, no added filter.
- **V1H:** Converter `[v,a,j]` output at each original Kistler Header, once per physical sample.
- **A-DS / ADS:** raw samples selected at 10 ms ticks, each once, with their physical Header.
- **V1H-DS / V1HDS:** Converter output selected at the same 10 ms ticks as ADS, at the physical Header.
- **V1:** the same selected physical samples, causally forecast to the first subsequent real IMU Header. The source Kistler Header remains recorded separately; the filter is queried only at nonnegative age. No timestamp is assigned to an unfused raw sample as if it were a new physical measurement.

The Converter implementation was checked against `ekf_converter/include/velocity_sensor_filter.hpp` and its call sites in `ekf_converter/src/ekf_converter.cpp`. It is a `[velocity, acceleration, jerk]` Kalman model (`sigma_a=1`, `sigma_r=0.01`) queried at the Converter output timestamp; it is not a simple moving average. The original implementation permits a query before the latest sample and can extrapolate backward; V1 rejects negative query age. On a gap over one second it clears initialization, while reinitialization preserves the filter covariance. The original Converter also chooses Wheel vx under its low-speed/fallback conditions and publishes Kistler vy when Kistler is selected. This ablation isolates the Kistler filter and time alignment; it does not reproduce the full Converter Wheel arbitration/output path.

## Verification

Release build passed. All four test targets passed: Core, Adapters, Periodic Candidate, and Converter Speed Filter. The added checks cover backward-query age reporting, step settling/dropout restart behavior, and NDT outlier rejection followed by recovery.

On every run, A reproduced the archived event trace exactly in accept/fuse decisions. Maximum A-state differences were `3.48e-13 m` position, `2.70e-13 m/s` velocity, `4.02e-14 rad` attitude, `2.29e-15` gyro bias, and `4.74e-15` accelerometer bias. No candidate run hit its wall-timeout.

## Results

Median of the six windows, using each window's 100 Hz samples:

| Candidate | Lateral position step P95 | Lateral position/velocity residual P95 | Map jerk norm P95 | Position offset from A P95 |
|---|---:|---:|---:|---:|
| A | 4.10 mm | 4.29 mm | 232.2 m/s³ | — |
| V1H | 2.89 mm | 3.24 mm | 137.0 m/s³ | 7.9 mm |
| ADS | 5.29 mm | 5.50 mm | 230.9 m/s³ | 90.8 mm |
| V1HDS | 2.87 mm | 3.51 mm | 134.1 m/s³ | 64.9 mm |
| V1 | 2.92 mm | 3.56 mm | 131.8 m/s³ | 66.0 mm |

These are relative trajectory/continuity measures. There is no independent truth in this dataset sufficient to claim an absolute accuracy improvement. Lateral step size is not interpreted as error by itself.

V1H isolates filtering without Header movement: its lateral step P95 was lower than A in all six windows, by 28–52%; jerk P95 was lower by 29–61%. Its 100 Hz trajectory remained close to A (window P95 position offset 7.8–12.6 mm). Converter filtering reduced raw per-sample speed step P95 from `0.66 m/s` to `0.049 m/s` vx and `0.046 m/s` vy. The filtered-minus-raw RMS was `0.252 m/s` vx and `0.247 m/s` vy. Irregular-sample cross-correlation peaked at 0 ms for vx and 2 ms for vy (peak correlations 0.998 and 0.741); this is a descriptive alignment statistic, not a transfer-function or phase-delay measurement.

ADS shows that sample-rate reduction alone did not improve continuity: lateral step P95 was 5.01–5.65 mm across windows versus A's 3.75–4.56 mm. Filtered decimation (V1HDS) restored the lower step and jerk metrics, but trajectories moved farther from A (window P95 offset 4.5–8.2 cm). Thus the dominant measured continuity change is the filtered velocity content; decimation alone is not beneficial. V1 and V1HDS were close in all six windows. V1 used 76,157 unique physical Kistler IDs once, with zero duplicate IDs and no invalid forecasts; 277 of 76,434 selected samples were superseded before the next IMU Header and therefore were not fused. V1 age was 3.71 ms P50, 6.64 ms P95, and 16.23 ms maximum. This is a trace-derived source-to-query interval, not ROS callback-arrival latency.

Across the six windows, A had 42,857 raw Kistler update traces and 3,438 LiDAR update traces. Each candidate retained 3,438 LiDAR updates; the LiDAR pure-update lateral P95 (maximum of per-window P95) was 4.76 mm in A, 4.78 mm V1H, 5.38 mm ADS, 5.62 mm V1HDS, and 5.68 mm V1. The corresponding Kistler pure-update lateral P95 maxima were 2.18 mm, 0.68 mm, 4.81 mm, 1.79 mm, and 1.84 mm. These values measure isolated measurement-update changes at the observation Header, not normal propagation. All velocity candidate updates in these windows were accepted by the current update path; this does not establish robustness against outliers or an independent velocity NIS gate.

## Interpretation and limitations

1. Filtering and time compensation are separable: V1H improves continuity without moving the physical Header. Reducing update frequency without filtering (ADS) worsens the tested continuity measures. V1 time forecasting adds only a few milliseconds of trace-derived age and produces results close to V1HDS; it does not show a clear benefit over V1HDS in these metrics.
2. The filtered samples are derived from the same raw Kistler history and are strongly time-correlated. All candidates used `R=0.26` to isolate the input/time factors; the Converter model's internal velocity variance was logged but was not used as ESKF `R`. In the six windows, Converter's internal sample-time variance was about `8.92e-6 (m/s)^2` median and its forecast variance about `8.93e-6 (m/s)^2` median. Those are model covariances based on Converter's own `sigma_r=0.01` assumption, not a calibrated effective measurement R for this ESKF. Therefore this experiment does **not** validate `R=0.26` as a statistically consistent covariance for the filtered candidates, nor does it establish a production-ready filter configuration. Estimating effective R/correlation requires an independent reference or a joint error model; the available trace alone does not identify it safely.
3. The trace preserves event Header and commit order but lacks callback-arrival timestamps. It cannot quantify transport delay, wall-clock queue delay, or actual ROS scheduling latency. The reported V1 ages are based on physical Kistler Header to queried IMU Header only.
4. No ROS/NDT/bag replay was run in this phase. Candidate modes remain isolated; production A, NDT Seed, Deskew, Observer, and output routing are unchanged. No absolute localization accuracy conclusion is made.

## Reproduction

Build and tests:

```bash
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
colcon --log-base /tmp/i8b2a_log build --base-paths /home/ltc/flyagle/eskf_localizer \
  --packages-select eskf_localizer --build-base /tmp/i8b2a_build \
  --install-base /tmp/i8b2a_install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
export LD_LIBRARY_PATH="/tmp/i8b2a_build/eskf_localizer:/tmp/i8b2a_build/eskf_localizer/lib:${LD_LIBRARY_PATH}"
ctest --test-dir /tmp/i8b2a_build/eskf_localizer --output-on-failure
```

Replay invocation (repeat for `A V1H ADS V1HDS V1`):

```bash
i8b2_replay full_event_trace.csv full_event_trace.csv.seed.csv OUT_PREFIX MODE \
  --duration-s=1145 \
  --windows=836:870,888:910,921.214946:941.214946,974:1000,1025:1075,1121.214946:1141.214946 \
  --wall-timeout-s=900
```

Analyze with `analyze_i8b2a.py RUN_DIRECTORY 1792252428095245774 OUTPUT_DIRECTORY`. The source-tagged update trace is emitted by the I8-B2a replay source. Compact metrics and replay summaries are archived at `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8b2a_velocity_time_decomposition_2026-12-02/`; the large original trace remains in its I7-G archive.
