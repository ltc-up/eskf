# I8-B3 — V1H dynamic response and correction recovery

Date: 2026-12-02. Parent: `41718d5`. Production A and all ROS output routes are unchanged.

## Decision

V1H remains a useful isolated research candidate, but **is not ready for production integration**. Normal fixed-input motion windows retain the I8-B2a continuity gains and show almost identical NDT correction recovery to A. However, the `[v,a,j]` filter amplifies part of the 1–3 Hz band and adds approximately 32–38 ms phase delay there; a short lateral-speed disturbance produces a larger lateral position excursion than A. Filtered innovations are highly correlated. The current candidate also lacks automatic gap-reset invocation and prefilter rollback/validation when a downstream observation is rejected. These issues should be addressed through input validity, timing and correlated velocity-error modeling before state-dimension ablation or production deployment. No R tuning or new smoothing algorithm was introduced.

## Data and boundaries

Normal A/V1H states, full covariance and exact-Header measurement-update diagnostics were regenerated with the current research executable and checked against I8-B2a. The normal runs continuously replayed 537,101 I7-G causal events from the true 15D seed with a 500 ms replay horizon. A accept/fuse decisions were identical to the archive; maximum position difference was `3.48e-13 m`. This phase also ran paired offline stress cases from the same seed and extracted selected reference topics from indexed MCAP. No ROS node, NDT process or bag playback was started.

Both candidates use the same physical Kistler Headers, original update frequency, Kistler axis selections, full 3D lever arms, fixed NDT inputs and `R=0.26`. Stress cases are deterministic payload interventions; they preserve the surrounding causal order, propagation mathematics and replay history. No checkpoint cold start or arbitrary covariance reset is used. Evaluation uses six common windows relative to the seed: 836–870, 888–910, 921.214946–941.214946, 974–1000, 1025–1075 and 1121.214946–1141.214946 seconds.

## Dynamic response

`analyze_i8b3.py` interpolates the irregular physical samples to 250 Hz, applies the same anti-aliasing polyphase resampling to raw and filtered signals, and estimates spectra at 100 Hz. This is analysis only; no resampled observation is fed to ESKF. Welch/CSD segments contain up to 1,024 samples, use linear detrending and SciPy defaults for overlap/window. Phase delay is `-arg(Sxy/Sxx)/(2πf)`; it is neither output state age nor group delay. Phase-delay summaries retain bins with coherence >= 0.6.

Six-window ranges for sensor-frame vy, based on each window's median band response:

| Band | Amplitude ratio V1H/raw | Phase delay |
|---|---:|---:|
| 0.2–1 Hz | 1.01–1.03 | about −12 to +8 ms |
| 1–3 Hz | 1.38–1.42 | about 32–38 ms |
| 3–8 Hz | 0.64–0.69 | about 33–35 ms |
| 8–20 Hz | 0.26–0.27 | about 14–15 ms |

Coherence after anti-aliasing is approximately 0.99–1 in these bands. The old irregular-sample wideband correlation result of 0–2 ms therefore does not describe band-specific vehicle dynamics. Small low-frequency phase lead is possible in this derivative-state model and should not be confused with access to future measurements. The script additionally computes the fixed-4-ms steady-state transfer function directly from the same filter equations as a mechanism check. The report JSON contains both vx and vy results.

Source-fidelity correction: the original `ekf_converter/include/velocity_sensor_filter.hpp` uses C++ expressions such as `1/20`, `1/8` and `1/6`. Integer division zeros these terms, leaving `Q=diag(0,0,dt)` at sigma_a=1. The already-existing V1H candidate uses the full continuous integrated Q with floating coefficients. A/H, sigma_a and sigma_r match the reference, but Q does not reproduce the actual compiled legacy expressions. Therefore the previous assertion of an exact Converter reproduction is withdrawn. This phase preserves V1H's numerical behavior and records both Q choices' fixed-dt transfer responses; it does not silently change the reference or rerun a different filter under the V1H label. At 2 Hz both models have gain about 1.55 with 32.7 ms phase delay, consistent with the empirical dynamic amplification. Their gain difference at fixed 4 ms is below 1e-8, so this source-fidelity discrepancy does not explain the observed amplification or justify a parameter change.

Local vy peak matching uses identical 210 ms Savitzky–Golay envelopes only for event identification, prominence >= 0.05 m/s, >= 0.5 s separation, and a ±250 ms filtered-peak search. Of 233 raw peaks, 12 hit the search boundary; the remaining 221 had signed peak shift P5/P50/P95 approximately −170/30/110 ms. These extrema are not unique ground-truth maneuver onset labels: noisy or nearby peaks can match ambiguously. Use the band response and the plotted six windows alongside this distribution, rather than treating 30 ms as one universal delay.

## Input anomalies and rejection behavior

The full retained event trace contains 193,283 Kistler events: no nonfinite payload, nonincreasing Header, >1 s Header gap, bad status or rejected update was found. The V1H replay subset contains 190,487 unique physical samples; median interval is 4.007 ms and maximum 11.323 ms. The trace is downstream of production input management, so this does not certify all raw bag/device inputs.

Five new characterization tests establish candidate limitations without changing its parameters or production code:

1. `HeaderOnlyPathDoesNotInvokeLegacyTimeoutReset`: `push()` followed by `atMeasurementTime()` does not invoke the original `query()` timeout. A two-second input gap retains derivative/covariance memory. Thus the I8-B2 query-time reset test did not validate V1H's actual path.
2. `NonfiniteSamplePoisonsLaterFiniteSamples`: a NaN pushed into the candidate can poison later finite outputs indefinitely. Candidate `status_good` alone does not provide a finite-input guard.
3. `SpikePersistsAfterRawInputReturnsToNormal`: one finite spike affects subsequent filtered samples after the raw input returns to normal.
4. `Replay.RejectedVelocityDoesNotRollbackExternalPrefilter`: a velocity observation rejected by replay leaves the already-updated external filter state changed. A following normal sample remains contaminated. This test uses a finite speed spike and the actual 5 m/s physical residual guard (`OPTICAL_SPEED_MISMATCH`) with valid `R=0.26`; it does not invent a velocity NIS gate.
5. `Replay.PrefilterCanHideRawSpikeFromPhysicalResidualGuard`: after filter warm-up, a raw 10 m/s lateral spike is rejected by A but its attenuated filtered value is accepted by V1H and changes velocity. Input validation after preprocessing does not preserve the original physical-input protection.

The original converter's >1 s timeout is invoked by `get_velocity(t)`, and its reinitialization retains P. V1H currently makes no such query between physical samples. These findings are documented failures of candidate engineering behavior, not successful anomaly protection. They require a subsequent reviewed fix and regression tests before integration; rejection-aware state handling must distinguish invalid physical input from a valid sensor update rejected because ESKF's current hypothesis is wrong.

## Correct NDT correction and recovery

Paired stress runs apply the same intervention to A and V1H and compare each against **its own unmodified nominal run** at identical 100 Hz Headers. Body-lateral deviations are computed with the nominal full quaternion and common `base_link` position. This is a recovery-to-nominal test, not localization truth.

Interventions:

- At 840.0–840.3 s, shift incoming NDT positions by +0.3 m along the observation's local lateral axis, then restore the original correct fixed NDT. This induces a state error through the normal measurement/Joseph/replay path, preserving its covariance and history. It is not an arbitrary direct 15D state overwrite.
- At 895.0–895.2 s, add +0.5 m/s to Kistler vy before either A fusion or V1H preprocessing, then restore original raw input.
- At 925.0–926.2 s, omit Kistler observations and resume the physical sequence afterward.
- At 1030.0–1030.5 s, omit NDT observations and resume the original correct fixed NDT.

Recovery time is the first post-release 100 Hz slot after which absolute lateral deviation stays <=5 mm for the **remainder of the eight-second recording**, with at least 0.5 s confirmation. This excludes an early threshold crossing followed by overshoot. Both modes use the same absolute threshold, irrespective of their peak deviation. Tail statistics cover the last 0.5 s of the eight-second post-release interval. The four interventions are spaced by tens of seconds in a single continuously warmed run.

| Intervention | Peak A / V1H | Recovery A / V1H | Tail lateral A / V1H |
|---|---:|---:|---:|
| NDT-induced lateral state error | 46.46 / 46.46 mm | 3.875 / 3.875 s | 0.179 / 0.179 mm |
| Kistler vy disturbance | 85.59 / 102.29 mm | 4.075 / 4.085 s | 2.216 / 2.230 mm |
| 1.2 s Kistler outage | 49.55 / 31.55 mm | 3.015 / 2.205 s | 0.113 / 0.033 mm |
| 0.5 s NDT outage | 18.95 / 18.96 mm | 2.865 / 2.865 s | 0.215 / 0.217 mm |

The recovery JSON and curves include actual state deviation, speed and attitude recovery, plus counts of resumed NDT updates. A/V1H convergence after the correct NDT resumes is comparable in these cases; acceptance alone is not the evidence. The vy disturbance has approximately 19.5% larger peak position impact in V1H, despite its normal-window continuity benefit. The better outcome for this specific Kistler outage does not validate the missing timeout-reset mechanism, especially for different maneuvers or longer outages. These are small, physically plausible perturbations; a gross wrong-map branch or delayed closed-loop NDT recovery remains untested.

## Innovation and covariance

In the six normal windows, Kistler innovation lag-one correlations are approximately:

- A: vx −0.035 to −0.008; vy 0.034 to 0.092.
- V1H: vx 0.942 to 0.946; vy 0.940 to 0.960.

Median Kistler NIS drops from about 0.49–0.57 to 0.036–0.045. These use the actual Joseph-update `nis`; the legacy non-robust path's unpopulated `raw_nis=0` field is deliberately not used. Current Kistler observations have a 5 m/s physical residual guard and the shared correction-domain guards, but do not set an independent NIS rejection threshold. A smaller NIS and smoother innovation therefore do not certify a better calibrated filter or reliable spike rejection.

P diagonal evolution is nearly unchanged at equal R and nearly equal H. Across window medians, map velocity variances are approximately `[0.00546, 0.00368, 0.01577] (m/s)^2` in both modes. NDT NIS P95 and all 3,438 accepted normal-window NDT updates are also comparable. Meanwhile filtered innovations exhibit substantial temporal correlation: these repeated updates cannot simply be treated as a new independent sensor with Converter's internal P as R. Neither innovation whiteness nor NEES consistency has been established for V1H. No independent true 15D state is available for a NEES test. No R was adjusted to force NIS toward a target.

## GNSS/INS reference audit

An indexed, topic-filtered read of `/media/ltc/T7/loop10_loc` extracted only VectorNav GPS/GPS2/INS quality in the six windows, in about 38 s wall time. INS mode was 2, but its position uncertainty was 9–15 m; it is unsuitable for fine trajectory accuracy judgment. Primary GPS had 855 fix=8 messages out of 860; median horizontal uncertainty was approximately 3–4 cm. GPS2 had degraded/faulted intervals and was not used as the comparison reference.

Primary GPS screening requires fix=8, >=15 satellites, valid position/uncertainty groups, each horizontal uncertainty in (0,0.1) m, record-to-Header difference <50 ms and at least two seconds of continuous valid data after gaps or quality loss. This retains 767 samples across the six windows. Comparison uses WGS84 ECEF-to-ENU with the archived map origin `(24.4710399°,54.605548°,0 m)`, the full quaternion at the original GPS Header, and the archived base-to-antenna lever `[3.247,0,0.583] m`. GPS altitude is projected to the map datum as in the production horizontal adapter. No rigid transform or time shift is fitted to favor either candidate.

| Window start | Samples | GNSS horizontal residual P95 A / V1H | GNSS body-lateral residual P95 A / V1H |
|---|---:|---:|---:|
| 836.0 | 145 | 1.678 / 1.676 m | 0.794 / 0.794 m |
| 888.0 | 99 | 1.912 / 1.911 m | 0.885 / 0.886 m |
| 921.215 | 89 | 1.725 / 1.728 m | 0.581 / 0.582 m |
| 974.0 | 119 | 1.242 / 1.245 m | 0.665 / 0.664 m |
| 1025.0 | 227 | 1.654 / 1.650 m | 0.825 / 0.827 m |
| 1121.215 | 88 | 1.696 / 1.696 m | 0.573 / 0.575 m |

The candidate differences are millimetres against metre-scale systematic residuals. Good receiver quality does not verify the map datum/antenna survey or receiver physical latency. Record-to-Header age is not an independent measurement of receiver latency. These data support an engineering GNSS residual comparison, but **do not resolve absolute accuracy or prove V1H improves it**. A calibrated reference/datum/time validation is still required.

## Build, resources and reproduction

Release build and all 69 tests passed: Core 30, Adapters 10, Periodic 21, Converter 8. Five added tests intentionally characterize limitations rather than declaring anomaly handling correct. Production source files are not changed.

Paired full causal warm-up plus selected stress-window diagnostics used approximately 8.32 s wall / 18.5 MiB RSS for A and 15.05 s / 25.4 MiB for the V1H executable. The V1H executable also maintains an internal A reference and writes more CSV output, so this is total tool cost, not an isolated prefilter CPU benchmark or ROS real-time certification.

```bash
# Build/test with the same ROS/workspace overlays as I8-B2a.
colcon --log-base /tmp/i8b3_log build --base-paths /home/ltc/flyagle/eskf_localizer \
  --packages-select eskf_localizer --build-base /tmp/i8b2a_build \
  --install-base /tmp/i8b2a_install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ctest --test-dir /tmp/i8b2a_build/eskf_localizer --output-on-failure

# Run separately for A and V1H, from the same original trace/seed.
i8b2_replay TRACE SEED OUT_PREFIX MODE --duration-s=1080 \
  --windows=836:870,888:910,921.214946:941.214946,974:1000,1025:1075 \
  --wall-timeout-s=120 --i8b3-stress

python3 audit_i8b3_reference.py /media/ltc/T7/loop10_loc REFERENCE_OUT
python3 analyze_i8b3.py NORMAL_RUNS STRESS_RUNS ANALYSIS_OUT \
  --reference REFERENCE_OUT/reference_quality.csv --trace TRACE
```

Normal A/V1H commands are documented in I8-B2a; rerun those when the derived files are unavailable. Stress-mode archive mismatch counters are expected because inputs are deliberately changed; they must not be cited as an A baseline-reproduction failure. `i8b3_stress` is explicitly recorded in each run summary.

Artifacts: `/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8b3_v1h_response_2026-12-02/`. They include metrics, derived curves, figures, reference quality, test XML, run summaries, resource usage and compressed derived state/update CSVs. Original bag/map and I7-G causal inputs remain in their existing locations.
