# FA3 research source

FA3 is an isolated continuation from FA2 commit `320d20df8d472e5cb1c0417896ff87f364845c4c` on `codex/fa3-ndt-surface`. Production sources, default configuration, raw bags and production maps were not modified. Native probe builds and all large result artifacts are stored in `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/`.

## Reproduction

From repository root:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. python3 -m research.adaptive_ndt_20261210.fa3.synthetic.check_candidates --output /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/synthetic_h1_matrix.json
research/adaptive_ndt_20261210/fa3/build.sh /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/build
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/replay_native_baseline.py
OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/run_fa3_sentinels.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/audit_dynamic_gradient.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/audit_native_equivalence.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/audit_h1_gradient_contribution.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/analyze_ndt_block_influence.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/run_tests.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/finalize_fa3.py
PYTHONDONTWRITEBYTECODE=1 python3 research/adaptive_ndt_20261210/fa3/evaluation/archive_manifest.py
```

The real runner consumes immutable FA2 frozen source/map/seed/GT inputs. E1 and T8 are development/regression data. The seven-frame gate failed, so full E1/T8, independent holdout, damage cases, CUDA and ESKF integration were intentionally not run.

`optimization/candidate_math.md` is the preregistered objective definition; `historical_audit/` records source and FA2 output qualifications; `synthetic/` contains deterministic derivative and extrema checks; `evaluation/` contains frozen-input runners, native-score equivalence, association-boundary and uncertainty reanalysis. `native/native_ndt_probe.cpp` is a research-only copy of the FA2 native export probe.
