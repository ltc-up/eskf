# FA8 preregistration — 2026-12-16

## Base and data

- Git base: FA7-R final commit `ab79213`; research branch `codex/fa8-spatial-bias-limit`.
- Main records: SIM-1 `eskf_ndt_omp_full2` (4597 NDT headers), its `events.csv` and output MCAP; FA7-R exact-Header scored table; SIM-0 GT map-base trajectory; FA7-R frozen E1 source/ROI snapshots for geometry checks; NM8 same-process mirror archives.
- All derived bulk data and plots go to `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/`.
- No production source/config/map/bag mutation, no new matcher, no UDF/G1/PF/joint objective, no CUDA/ESKF integration.

## Frozen analysis

1. Recheck every NDT row against unique observation ID + scan Header. Recheck `events.csv` LIDAR innovation against its source convention and MCAP lidar observation/match records where present. State in each output whether Seed is the NDT callback's nearest configured Header or an exact consumer record. Prior is only valid when exact observation ID and Header match.
2. Retain the FA7-R cross-lap pair table as historical evidence. Reconstruct route phase from cumulative GT arc and frozen loop length 2965.904153 m; use 5 m phase cells for repeatability audit, but model prediction uses fixed 25 m phase bins, fixed 1-bin circular median smoothing, minimum support from at least two distinct training laps. Unsupported bins issue zero correction and remain in coverage denominator.
3. Prediction folds hold out one complete lap. B0: zero correction; B1: training-only global median; B2: training-only spatial median; B3: fixed ridge linear regression on speed, signed yaw-rate, signed curvature, lateral acceleration proxy, and sideslip; B4: additive spatial + motion residual model; B5: deterministic phase permutation of B2 training labels (seed 20261216). No fold's held-out GT is used for fit or parameter selection. Estimate lateral, longitudinal and yaw independently. Report all rows, coverage, and unsupported zero-correction rows. Report Oracle phase-indexed results separately from XY nearest-route estimated-pose indexing.
4. Repeatability controls: (a) distinct 5 m route cells paired by same sign, (b) fixed random phase derangement, (c) circular phase shift by one quarter-loop; compare per-cell/lap summaries, not pooled pair pseudo-samples. Exclude |lateral error|<1 cm only in a named sensitivity view. Bootstrap contiguous 100 m route blocks and lap blocks; report limited lap count.
5. Map geometry: one fixed 1.5 m Euclidean support radius for both raw and 0.8 m ROI; raw map fit defines a valid plane/support neighborhood, ROI fit is performed over the same spatial ball. Require >=20 raw / >=8 ROI points, planar scatter ratio <=0.04, non-line ratio lambda1/lambda2 >=0.10, RMS <=0.15 m; orient normals by deterministic positive-z, then positive-y, then positive-x sign. Report all Source queries and each support/fit/compatibility count. This is same-origin representation audit, not an independent map truth.
6. Motion: inspect NM8 native same-process mirror and K1/K2/K3 changes. Run C/D/E only if a complete estimator from initialization plus per-axis observation removal is available without state-only checkpointing or gain-row masking. Otherwise produce a qualification record with exact missing capability and keep M-C/D/E NOT_RUN; do not infer vy's effect from K gain masks.

## Gates / interpretation

- Cross-lap evidence is descriptive unless grouped by physical phase/lap. Pair count is never treated as independent sample count.
- Offline spatial prediction is a GT-supervised upper bound. A map-only attribute model must be trained/validated on held-out physical route segments to support a transferable geometry mechanism. No spatial correction table is a deployable result.
- Candidate promotion requires both held-out-lap predictability and non-GT geometric evidence, plus a separate actual NDT single-variable validation. FA8 does not start a candidate unless both conditions pass.
- A negative or insufficient result does not certify the map, motion model, or GT; it bounds the evidence in the archived deterministic SIM-1 run.
