# Historical audit map

This directory records the reproducibility boundary. The inspected source is
in the committed FA1/NM3–NM8 ancestors; FA2 does not rewrite historical results.

| System | Actual source entry point | FA2 check |
|---|---|---|
| PCL-OMP native NDT | installed `ndt_omp` library; read-only source under `/home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp` | overlay probe exports DIRECT7 Gaussian cells, per-source associations/responses, score, Hessian and endpoint; seven exact frozen endpoint checks |
| FA1 bounded Patch | `research/adaptive_ndt_20261210/fa1/geometry/gaussian_patch_field.py`, `fa1/optimization/patch_registration.py`, `fa1/geometry/run_frozen_e1_patch.py` | construction replay, coverage/distance bins, exact all-disk query comparison and fixed Welsch ablation |
| FA1 UDF | `fa1/historical_audit/udf_field_impl_snapshot.py`, `fa1/udf_phase/t8_phase_sentinel.py` | reuses stored phase endpoints; full-pose GT was re-evaluated at exact Header |
| NM1 surfel field | `research/adaptive_ndt_20261210/nm1` and report `docs/adaptive_ndt_20261210/16_NDT_UDF_CACHE_MIXTURE_AND_GEOMETRIC_UPDATE.md` | inherited valid negative for tested pseudo-likelihood; not duplicated as another implementation |
| NM3 field | `research/adaptive_ndt_20261210/nm3/nm3_field.py`, `stage1_synthetic.py`, `stage2_align.py` | inherited score/derivative and cache initialization warnings; no new substitute NDT backend |
| NM5 objective | `research/adaptive_ndt_20261210/nm5_objective.py` | inherited frozen-association target-profile bias evidence |
| NM8 GT and Source cap | `research/adaptive_ndt_20261210/nm8/evaluate_source_cap.py`; `docs/SIM1_COORDINATE_CONTRACT.md` | full-pose SIM-0 map-base GT same-Header Slerp and no extrapolation; E1 uses archived exact Header pairs |

Specified commits were verified reachable from the FA2 base commit:
`5251e38`, `23d853b`, `a3a4b58`, `a508240`, `9ec6df9`, `78416c2`,
`9f945d6`, and `5741b6a`. External archives and dynamic-import paths are
recorded directly in the external FA2 `manifest.json`; absent historical
source is never inferred from a report summary.

The FastVGICP retrospective evidence and STOP semantics remain as recorded in
the FA1 report: this phase did not reconstruct stderr or claim an unobserved
failure subcause. FA2's native NDT probe is an overlay and does not patch the
installed/production matcher.
