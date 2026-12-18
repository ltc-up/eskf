# FA7: spatial bias, continuous-field complementarity and motion model audit

This branch is a research-only continuation from FA6-R `a8bfdaf`; the FA6-R fixes in `14f50b1` are retained. Production localization, ESKF, defaults, original bag, and map were not edited.

The large frozen inputs, MCAP, PCD exports, caches, per-frame results, plots, and manifests are in:

`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15/`

## Reproduction

Run these in order after the external inputs are available:

```bash
python3 research/adaptive_ndt_20261210/fa7/evaluation/extract_prior_and_rebuild_qualification.py
python3 research/adaptive_ndt_20261210/fa7/build.sh
python3 research/adaptive_ndt_20261210/fa7/evaluation/export_native_gaussians.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/same_pose_objective_analysis.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/validate_same_pose_math.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/aggregate_fa7_results.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/nuisance_profile_diagnostic.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/seed_perturbation_diagnostic.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/geometry_residuals.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/sim1_spatial_dual_arm.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/motion_kinematic_ab.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/finalize_fa7.py
```

`native_ndt_probe_fa7.cpp` uses the installed PCL-OMP implementation to obtain true voxel keys and frozen DIRECT7 support. The P2 runner verifies source/map hashes and per-point native key identity before evaluating gradients.

## Status

FA7 found directionally different local objectives, but no non-GT online selector qualified a joint matcher. G1-B remains a diagnostic candidate with cross-bend regressions. FA7-M verifies the production planar equations and runs a small open-loop M-A/M-B comparison; native 15D `vy`-only ESKF ablation and motion-model Seed-to-NDT are not run. See [FA7 results](../../../docs/adaptive_ndt_20261210/FA7_SPATIAL_BIAS_RESULTS.md) and the external `REPORT.md`.
