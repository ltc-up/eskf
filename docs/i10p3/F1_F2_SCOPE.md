# I10-P3 E5 fixed-observation scope

I10-P2 G0 odometry shows 0–280 s is almost entirely stationary (median speed about 0.012 m/s), 280–450 s is the static G1 failure window (G0 max 0.138 m/s), 450–650 s is departure (P95 about 5.01 m/s), and 650–925 s is the actual first-lap dynamic section (median 10.13 m/s, P95 19.14 m/s, max 19.86 m/s). Therefore a fixed-replay F1 experiment that stops at 280 or 470 s is **not** a normal-dynamic ablation. Each dynamic F1 run must replay from original initialization to at least a predeclared 650–870 s interval, with identical recorded atomic G0 LiDAR poses, IMU, Kistler and Wheel. Reinitializing at 650 s is invalid without a full state/P checkpoint.

Four YAMLs under `research/i10p3/config/` change only the LiDAR XY base variance (0.25, 0.50, 0.05 or 0.01 m²), keeping Z 0.25 m², attitude σ1°, fixed reference gate, 5 m/5° physical gate, actual NIS gate, speed R, Q, modes and initial P fixed. Replays are fixed-backend tests; they do not re-register scans or feed candidates' Seed into a matcher. The single primary comparison is both backend state/diagnostic effect and deviation from the identical frozen G0 observation sequence, not absolute localization accuracy.

The G0 live 650–925 s diagnostic samples report Kistler vx/vy `KISTLER:ACCEPT` 2,796 times and Wheel `KISTLER_VX_SELECTED` 2,796 times. Thus the dynamic section has actual lateral speed constraints, unlike static 280–450 s. F2 remains conditional: LiDAR F1 and state cross-gain diagnostics must first reveal an interpretable speed-information issue. Kistler R changes do not cure invalid Kistler status in the static G1 window, and no Kistler parameter scan is justified there. The archived GNSS reference is not independent absolute truth.

## F1 results

Four fresh replays from original initialization to sim 894.8 s, same binary/config except the LiDAR XY base variance, same recorded G0 fixed observation stream, original Header windows: `R-G0_f1_025` (0.25 m², baseline), `R-G0_f1_050` (0.50), `R-G0_f1_005` (0.05), `R-G0_f1_001` (0.01). In 650–870 s every run has 2,200 diagnostic samples with Kistler vx/vy ACCEPT, Wheel ACCEPT and KISTLER_VX_SELECTED — the dynamic section's lateral constraint is present as in the live G0 run. Each run has 4,397 LiDAR observations and 21,969 odometry pairs in the evaluation window.

| XY variance (m²) | path length (m) | net XY displacement (m) | mean v (m/s) | LiDAR ACCEPT / NIS gate | NIS p50/p95 | ΔXY vs 0.25: RMS / p95 / max (m) | Δyaw p95 / max (°) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.25 | 2263.19 | 542.78 | 10.283 | 4397 / 0 | 0.137 / 1.240 | — | — |
| 0.50 | 2263.04 | 542.78 | 10.283 | 4397 / 0 | 0.120 / 1.188 | 0.024 / 0.040 / 0.075 | 0.012 / 0.044 |
| 0.05 | 2263.42 | 542.80 | 10.284 | 4397 / 0 | 0.212 / 1.706 | 0.045 / 0.082 / 0.146 | 0.044 / 0.126 |
| 0.01 | 2263.53 | 542.86 | 10.284 | 4392 / 5 | 0.401 / 3.762 | 0.074 / 0.134 / 0.238 | 0.100 / 0.268 |

All four runs traverse the same trajectory: path length differs by 0.34 m over 2,263 m (0.015%), net displacement by 0.08 m over 543 m, and speed statistics are identical to three decimals. A 25× change in LiDAR XY base variance produces at most 0.24 m of position difference and 0.27° of yaw difference in 650–870 s, with no divergence, no gate cascade, and no covariance collapse. Tightening variance raises NIS as expected: 0.01 m² triggers 5 `NIS_GATE` rejections out of 4,397, i.e. tightening is not free, but the loop remains stable.

**Conclusion:** the LiDAR XY base variance is not the dominant information-allocation lever in the dynamic section, and this experiment finds no evidence that static/dynamic failure is caused or cured by it. F2 (adaptive/speed-dependent LiDAR variance) is therefore **not justified** by F1: an adaptive scheme would have to produce a state effect larger than a 25× static variance change, which produced ≤0.24 m here. F1 remains a fixed-backend test: it does not re-register scans, so it cannot exercise the front-end branch difference that dominates G1.
