# Historical implementation audit index

| Method | Located implementation | FA1 assessment |
|---|---|---|
| NDT-OMP | PCL-OMP headers/research overlay; reports 01/07/11 and frozen runner manifests | Baseline retained. In the measured baseline the optional More-Thuente retry loop was disabled; line-search configuration is runner-specific. |
| CUDA-NDT | production GPU matcher and archived audits | Fixed-map preprocessing/cache exists, but runtime identity and end-to-end timing were not requalified in FA1. |
| FastVGICP | vendored fast_gicp code, `vgicp_fixed.cpp`, E1 manifest and CSV | Exact candidate NO-GO for promotion. The cause of 16 stops at the iteration boundary is unresolved between inner LM failure and transform-delta threshold. |
| NM1 surfel | `e2_surfel_field.cpp`, report 13 | Valid NO-GO for that exact normalized multi-plane pseudo-likelihood; not all continuous surfaces. |
| T8 UDF | wrapper plus byte-identical external `udf_field_impl.py` snapshot | Actual interpolator located. Smooth-cell gradients pass finite differences; geometry extremum bias and real phase sensitivity confirmed. |
| NM3 probability fields | `nm3/nm3_field.py` and stages 1/2 | Preserve prior variant-specific NO-GO; do not relabel/repeat. |
| FA1 Gaussian patch | `fa1/geometry/gaussian_patch_field.py` | New research reference: synthetic geometry passed, preselected E1 sentinel failed promotion. |

See matrix.md and the independent external FA1 archive for per-method source, formula, and evidence boundaries.
