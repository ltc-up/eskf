# FA5 NDT continuous geometry field: research result

Branch `codex/fa5-continuous-geometric-field`; starting commit `5be5127d82fee313a5043251630683490ef4ed34`. Seven real frozen FA3/FA4 inputs were aligned with unchanged Source, ROI, first-consumed Seed and same-Header GT; production code, maps, bag and ESKF settings were untouched. This is a development-screening result, not independent accuracy qualification.

## Gates and actual alignment

Synthetic Gate 1: PASS; ideal coplanar value/tangential gradient and numerical derivatives are archived in `results/synthetic_gate1.json`. Native N0 qualified 7/7 with median |lateral| 8.31 cm. Positive paired improvement below means candidate reduced absolute lateral error against the *same-frame* N0.

| Arm | Qualified | Paired median lateral improvement | ≥5 cm better / worse | Median supported | Seven-frame gate |
|---|---:|---:|---:|---:|---|
| G0 | 7/7 | -0.53 cm | 1 / 0 | 36.8% | FAIL |
| G1 | 6/7 | +2.49 cm | 1 / 0 | 36.4% | FAIL |
| G2 | 6/7 | -3.77 cm | 1 / 2 | 38.8% | FAIL |
| G3 | 7/7 | -0.78 cm | 2 / 0 | 99.7% | FAIL |

Cross-axis medians describe all seven outputs, including any optimizer failures, and are not a success-subset comparison.

| Arm | Median abs lateral | Median XY | Median abs Yaw |
|---|---:|---:|---:|
| N0 | 8.31 cm | 22.39 cm | 0.0228° |
| G0 | 8.72 cm | 32.97 cm | 0.0582° |
| G1 | 4.58 cm | 30.09 cm | 0.0580° |
| G2 | 8.38 cm | 24.80 cm | 0.0737° |
| G3 | 3.56 cm | 27.20 cm | 0.0392° |

No pre-registered candidate advanced: `False`. The seven frames were used to reject specific implementations and expose support/solver issues; no E1 69, T8 89, new bend or damage experiment was run. G3S corrected sparse fallback semantics after seeing G3 support attribution and is excluded from the gate: 6/7 qualified, median paired lateral improvement +0.84 cm.

## FA4 failure mechanism and mathematical result

At six actual H2-D final outer rejection poses, 3/6 frozen gradients oppose full dynamic finite-difference gradients. 1 of their 36 finite-difference axes crosses a DIRECT7 boundary; one-sided results are archived. This demonstrates a real frozen-responsibility versus complete-objective direction mismatch in FA4; it does not alone establish the physical correctness of FA5 surfaces. FA5's normalized squared proxy includes spatial and Gaussian weight derivatives, exact finite-support radius search and separate physical-surface hypotheses. On ideal planes it has zero true-surface value and tangential gradient; two 2 cm-separated synthetic planes have a higher midpoint cost than either surface. This removes the tested voxel-center and plane-average artifacts, but finite fitted component quality and structure labels remain limiting.

## Map representation and sparse fallback

| Frame / map | Map points | Components | Seed supported | Gaussian-parent fraction | G1 / G2 |
|---|---:|---:|---:|---:|---|
| E1-475 M0_frozen_roi | 50299 | 4005 | 540 | 17.5% | 4.58 / 8.38 cm |
| E1-475 M1_same_raw_map | 1889612 | 8741 | 1658 | 12.2% | 7.59 / 4.73 cm |
| T8-1011 M0_frozen_roi | 121339 | 7555 | 707 | 18.7% | 10.02 / 16.69 cm |
| T8-1011 M1_same_raw_map | 4695800 | 15894 | 1274 | 17.0% | 8.65 / 8.47 cm |

M1 is the same physical `yas_north_0911.pcd` map before frozen ROI downsampling, cropped to the identical ROI bounds. Higher density increases component support, but the two preselected frames do not establish repeatable accuracy gain over N0. Online field query and full Python align timings are in the structured results; they are CPU research timings, not 20 Hz service qualification. The pre-registered G3 selected real-map-point constraints in many already supported regions, so it is not a clean FAR-like sparse-only ablation. G3S removes this semantic leak but remains exploratory and misses one qualified stop.

## Uncertainty and decision

The native negative-score Hessian and FA5 geometric gradient outer products were evaluated on the seven frozen endpoints in `results/direction_information.json`, with rotation scaled by the source RMS lever arm. They describe local curvature/sensitivity, not calibrated position error covariance. Native fitness, NDT score, local rank and support cannot identify a wrong absolute branch by themselves. FA3/FA4 spatial block influence evidence remains a local sensitivity proxy. No value is inserted into ESKF R.

Decision: stop this exact FA5 geometry formula from continuous/production/CUDA expansion. The main current limitations are incomplete reliable surface support, sparse valid Gaussian parent coverage, and mixed actual accuracy despite numerical correctness; G1/G2 also each have one iteration-limit failure. A next phase would need a map representation that covers the real scan without inventing surfaces, a truly sparse-only fallback with independent validation, and a verified common continuous objective before CUDA or ESKF consideration. The mathematical same-plane/no-support properties are reusable; no independent precision benefit has been proved.

## Reproduction and provenance

Run `python3 -m unittest research.adaptive_ndt_20261210.fa5.tests.test_continuous_field -v`, then `python3 -m research.adaptive_ndt_20261210.fa5.synthetic.run_gate1`, `...evaluation.audit_fa4_stalls`, `...evaluation.run_frozen_sentinels`, `...evaluation.run_sparse_repair`, `...evaluation.run_map_expression_diagnostic`, `...evaluation.direction_information`, and finally `...evaluation.finalize_fa5` from the worktree root. Full paths and input SHA values are in `results/candidate_alignments.json`; output SHA values are in `SHA256SUMS`. G3S and M1 are explicitly diagnostic after the main seven-frame gate.
