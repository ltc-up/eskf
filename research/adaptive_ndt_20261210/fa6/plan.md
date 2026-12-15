# FA6 preregistration (frozen before FA6 candidate runs)

Date: 2026-12-15. Base: FA5 commit `5c273e11eaa972d4415a3113ff27f14630973264`; branch `codex/fa6-geometric-field-validation`.

## Scope and inputs

Recheck the FA5 external archive and source before any new fits. Use exact frozen
Source/ROI/first-consumed Seed and same-Header full-pose GT. Seven mechanism
sentinels are those in the FA5 `candidate_alignments.json`. E1 diagnostic
expansion is all 69 actual capture-index rows joined by `header_ns` to
`analysis/gt_pairs.csv`; window labels come from that GT table and capture
header windows in the original run manifest, never from event-id arithmetic.

N0 is the captured native NDT match for the identical Source, ROI, and Seed.
Experiments are offline; no production code, config, map, bag, or ESKF is
modified. The source point ordering is preserved. Each frozen input is checked
against its recorded SHA256 before use.

## Factors

Primary diagnostic arms: N0, P0 (nearest raw map point + local PCA normal,
robust point-to-plane), G0 (FA5 finite-surface min), G1-A (FA5 transitive
component grouping), and G1-B (same formula and parameters, repaired grouping
only). 60 iterations remains the engineering budget. A 120 iteration run is
only a separately labelled diagnostic on formerly capped sentinel cases; it
cannot overwrite 60-step success status.

Seven sentinel 2x2 map/grouping diagnostic: G1-A/B x frozen 0.8 m ROI / same
physical high-density source map cropped to identical active bounds. This is a
same-map representation contrast, not an independent map oracle. Run only if
source identities and crop coordinates qualify.

## Status model

Record independently: `NUMERICAL_CONVERGENCE`, `GEOMETRIC_QUALIFICATION`,
`ENGINEERING_QUALIFICATION`, `DIAGNOSTIC_EXPANSION`, `CANDIDATE_PROMOTION`.

Numerical stop requires solver-reported successful termination or an explicit
small-step-and-small-objective plateau with finite pose, objective, and
Jacobian; iteration cap, no-op, line-search failure, non-finite values, and
boundary stops are distinct failures. Geometry status records support count,
spatial coverage, effective directional rank and observable dimension. Zero
support/zero information is `NO_GEOMETRIC_CONSTRAINT`; partial directional
rank is reported as `PARTIAL_DIRECTIONAL_INFORMATION`, not automatically
rejected as a numerical solve. Engineering qualification requires numerical
stop, nonzero reliable geometry support, no physical bound hit, and 60-step
budget. All others remain outputs for diagnosis, never successes.

## Expansion and promotion are separate

All 69 E1 frames run as the authorized diagnostic expansion if the G1 objective
and implementation pass basic finite/derivative checks, even when individual
frames fail the engineering budget. This does not change FA5's historical Gate
result. T8 full 89-frame data is run only if E1 shows at least two distinct
high-speed-bend windows with positive lateral paired median signal and no
obvious XY/Yaw exchange.

Candidate promotion requires: at least two different high-speed-bend windows
with lateral paired median improvement >= max(1 cm, 10% of N0 median absolute
lateral error); no new >=5 cm lateral worsening; median absolute XY error does
not worsen by >2 cm; median absolute yaw error does not worsen by >0.05 degrees;
no new catastrophic single-frame XY worsening >=10 cm or yaw worsening >=0.1
degrees; engineering-valid output rate is at least N0; no new wrong branch.
These are research screening thresholds, not production qualification.

## Numerical divergence checks

T8-1011 is the primary G1/G2 replay, followed by the other six sentinels.
Compare original G1-A, single-component direct formula, deterministic fixed
ordering/reduction, and G2's response path with Gaussian response fixed to one
and derivative fixed to zero. At identical poses cross-evaluate total and
per-point values/gradients. Record all SciPy objective evaluations including
unaccepted line-search probes, accepted callback iterates, L-BFGS direction,
step, objective decision, support/group identities, and float64 values. Run
repeat fits with fixed inputs to measure output determinism.

## Synthetic Gate

Test query-radius-external bridge, parallel layers at multiple separations and
normals, continuous guardrail/slow bend, orthogonal corner/adjacent pole,
phase changes, component order, duplicate coplanar support, no support,
rank-one geometry, and compact support boundary. Verify full objective
extrema and analytic derivatives. Smooth-region scale-normalized gradient
error target is 1e-5; boundary continuity is reported separately.

## Stop rules

Stop the G1-B real fits if repaired grouping fails finite/gradient checks or
introduces objective discontinuity. Run G0 independently regardless. Do not
run T8 if E1 has no cross-bend signal or displays consistent lateral-to-XY/Yaw
error exchange. No threshold or parameter may be changed after candidate GT
results are inspected. CUDA, ESKF, damage sweeps, and production changes are
out of scope.
