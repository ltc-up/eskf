# NM8: Native replay qualification and Kistler coupling

NM8 is a research-only study. Production defaults and the production checkout
were left unchanged. Large traces, MCAP inputs, binaries, and build products
are kept on the external volume under
`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/`.

## Results and limits

- The synchronized same-process N0/S0 native control passed Gate 1: 381,562
  paired state/event comparisons, zero mismatches. This qualifies the mirrored
  runner and its captured event sequence; separate bag replays still have
  arrival-order differences.
- The production right-error Kistler Jacobian passed all-15-state central
  finite differences (maximum absolute error `7.25e-8`, frozen limit `1e-6`).
- K1 (attitude gain rows 6–8), K2 (gyro-bias rows 9–11), and K3 (both) were
  run as same-input shadow ablations. In five NM7 development windows, fixed
  LiDAR 10 s paired XY changes are small and mixed; no independent motion
  validation passed. K3 diverged badly in one uninterrupted no-LiDAR stress
  run, so it is not a candidate for normal operation.
- K3 outage/recovery, independent 0.1–10 s motion horizons, scan-time causal
  prior tests, and true Seed-feedback closed loop remain unqualified/not run.
- The independent 0.2 m Source test with production's deterministic 5000-point
  cap showed a small bend-window signal, but it did not meet the frozen 5 cm
  frame gate consistently or establish continuous/20 Hz benefit.

The full classification and per-stage evidence are in
[`22_NM8_KISTLER_COUPLING_RESULTS.md`](../../../docs/adaptive_ndt_20261210/22_NM8_KISTLER_COUPLING_RESULTS.md)
and the external `REPORT.md`.

## Reproduction tools

- `audit_state_trace.py`: compare the legacy state trace clock label with
  same-run Header-stamped prediction output.
- `analyze_gain_shadow.py`: recompute paired GT metrics from complete shadow
  checkpoint/event captures; accepts the ablation run prefixes and frozen GT.
- `source_cap_align.cpp` and `evaluate_source_cap.py`: exact production-style
  CropBox, voxelization, deterministic 5000-point cap and NDT align comparison
  on the archived 69 frames.
- The production Jacobian finite-difference test is in
  `test/test_core.cpp` (`KistlerObservation.All15RightErrorCoordinates`).

Builds and tests used the isolated external build/install directories. No
production source, default config, original bag, or map was modified.
