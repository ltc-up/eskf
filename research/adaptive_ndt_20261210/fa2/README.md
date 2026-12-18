# Phase FA2 research workspace

This branch studies surface residuals while retaining native NDT support and
directional match information. Large data, fields, builds, and logs stay under
the external FA2 archive. Production code, defaults, map, and raw bag remain
unchanged; this phase does not alter ESKF observation models.

External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/`.

The preregistration is in that archive's `plan.md` and `manifest.json`. Reuse
FA1 phase endpoints and frozen inputs; do not rerun an align merely to reproduce
an existing endpoint. Qualification proceeds by gates: GT phase recheck,
Gaussian Patch support/association audit, then native NDT support-preserving
candidate. Native NDT uncertainty analysis continues even if that candidate
fails.

Core source files and roles:

- `geometry/native_surface_score.py`: exact DIRECT7 support and response
  reproduction plus H1 local finite-surface modulation and analytic gradient.
- `geometry/run_native_surface_sentinels.py`: N0/N1/H1 frozen E1/T8 sentinels.
- `geometry/audit_gaussian_patch_support.py`: FA1 construction/support and
  exact-all-disk query audit.
- `optimization/patch_welsch_ablation.py`: fixed one-metre Welsch contrast.
- `uncertainty/native_ndt_probe.cpp`, `analyze_native_ndt.py`: C++ native NDT
  export and curvature/block re-alignment study.
- `evaluation/finalize_fa2.py`: creates report tables from already-frozen
  outputs; it does not run alignment.

Build the overlay with `bash research/adaptive_ndt_20261210/fa2/build.sh
<external-build-dir>`. Run geometry tests with
`PYTHONDONTWRITEBYTECODE=1 pytest -q -p no:cacheprovider
research/adaptive_ndt_20261210/fa2/tests`. Large outputs belong in the external
FA2 archive, never in the Git repository.
