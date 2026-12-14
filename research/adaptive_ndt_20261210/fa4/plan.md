# FA4 preregistration

Date: 2026-12-14. Base: FA3 `c7179bc62dcf3a817d4acdf81a34604009b6390f`.

## Inputs and stages

Reuse only the seven FA3 E1/T8 frames (E1 475/843/1170/1911; T8
1011/1055/1099), their exact 0.8 m Source, ROI, native DIRECT7 Gaussian
export, first-consumption Seed, and same-Header GT. E1/T8 are development
regression inputs, not independent validation. GT is used only after solving,
and for the explicitly offline P0 interpolation diagnostic.

1. Audit FA3 output/code and compute P0 support/target diagnostics at Seed,
   native NDT endpoint, GT, and historical H2 proposals. For Seed-to-N0 and
   Seed-to-GT, evaluate fixed fractions 0.0 through 1.0 in 0.01 increments.
2. Compare H2-A (exact old behavior), H2-B (remove only the infinite support
   guard), H2-C (bounded Geman–McClure, matched outlier cap), and H2-D (C plus
   up to 9 outer backtracking fractions `1, 1/2, ..., 1/256`).
3. If D demonstrates valid seven-frame solver qualification, compare G0 nearest
   reliable plane, G1 DIRECT7 uniform geometry association, and H2 Gaussian
   soft weights under the same implementation budget.
4. Separately validate FA3 NDT spatial-block local influence on a preselected
   small subset; do not promote any proxy to a calibrated covariance.

## Frozen parameters

Keep FA3 map components, 1.5 m NDT voxel, DIRECT7, Gaussian `d2`, `eta=0.1`,
plane `sigma_g=0.05 m`, component point-count mixing, and 8 outer refreshes.
H2-A/B retain Huber delta 2 and outlier cost 2. H2-C/D use
`rho(u)=0.5*c^2*u^2/(c^2+u^2)`, `c=2`, so `0<=rho<2`; a no-Gaussian
outlier costs exactly 2. All Source points remain in the fixed N denominator.
No thresholds or parameters are chosen from GT results.

## Solver and success gates

Every candidate must have finite output, respect the same physical bounds,
strictly decrease the *recomputed dynamic outer objective* for accepted outer
steps, and report why it stopped. Iteration-limit, step stall, bound contact,
and finite cost alone are not convergence. A qualified result additionally
requires a stable outer fixed point (pose step <= 1e-6 m and unchanged DIRECT7
signature), or full dynamic projected gradient <= 1e-5 in scaled coordinates
where a smooth finite-difference check is valid. No GT-based output selection.

Seven-frame screening: all 7 valid engineering convergences, no new clear
wrong branch, lateral paired median improvement >= 0.01 m, improvement in
at least two distinct windows, and no new >= 0.05 m lateral worsening. Also
inspect XY, longitudinal, yaw, failures, and support; no success-subset-only
claim. If this gate fails, stop before E1/T8 expansion, damage tests, or
independent holdout.

## Explicitly not run unless gates pass

Full E1 69 / T8 89, independent continuous bend, missing-data cases, CUDA,
production integration, and ESKF fusion. No parameter sweep, new map oracle,
or replay of raw bags.
