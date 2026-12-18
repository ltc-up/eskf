# FA5 continuous geometry research

Independent research branch `codex/fa5-continuous-geometric-field`, based on FA4 commit `5be5127d82fee313a5043251630683490ef4ed34`. Production code and maps are read-only. Large results are stored under `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/`.

The external `plan.md` and `candidate_math.md` are frozen pre-result copies. `candidate_math_final.md` records the later G3S semantic correction separately. `gate_results.json` and `REPORT.md` are generated from the actual structured results by `evaluation/finalize_fa5.py`.

Run from this worktree root:

```bash
python3 -m unittest research.adaptive_ndt_20261210.fa5.tests.test_continuous_field -v
python3 -m research.adaptive_ndt_20261210.fa5.synthetic.run_gate1
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.audit_fa4_stalls
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.run_frozen_sentinels
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.run_sparse_repair
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.run_map_expression_diagnostic
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.direction_information
python3 -m research.adaptive_ndt_20261210.fa5.evaluation.finalize_fa5
```

The scripts that write under the external volume require host-side write permission in this desktop sandbox. The inputs are prior frozen E1/T8 captures and FA2 native Gaussian exports, so no bag replay is needed.
