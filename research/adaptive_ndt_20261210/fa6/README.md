# FA6: continuous geometric field validation

FA6 rechecks the FA5 G1 continuous normalized surface field. It separates
solver stop, geometric information, engineering eligibility, diagnostic
expansion, and candidate promotion. All large inputs/outputs remain on the
external research volume; frozen map, source, and seed are reused.

The original FA5 arm is retained as G1-A. G1-B changes only component grouping.
No production configuration, ESKF observation model, map, or bag is modified.

Reproducible entry points use Python 3, NumPy, SciPy, and the repository's FA1
PCD reader. Exact frozen inputs, commands, and source hashes are recorded in
the external FA6 manifest.

Reproduce synthetic checks with:

```sh
python3 -m unittest research.adaptive_ndt_20261210.fa5.tests.test_continuous_field research.adaptive_ndt_20261210.fa6.tests.test_qualification -v
python3 -m research.adaptive_ndt_20261210.fa6.evaluation.run_bridge_synthetic
```

The frozen E1 diagnostic, P0 point-plane attempt, seven-frame density/grouping
matrix, saved-trace audits, and result finalizer are in `evaluation/`. Their
data paths and replay commands are in the external archive's `manifest.json`.
`finalize_fa6.py` derives frame/window tables and promotion gates from the
structured records; run it after the archived experiments are present.
