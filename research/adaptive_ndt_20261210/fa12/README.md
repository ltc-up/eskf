# FA12 reproducibility

FA12 replays are performed by the shared `research/replay_test_runner/replay_test_runner.py`, with `closed_loop_runner.example.yaml` as the configuration template and `closed_loop.launch.py` for the ESKF/NDT stack. The FA12 support package is a research-only launcher. Map switching used a research overlay service `/fa12/switch_map`; it changed only NDT's map/config/cache and emitted epoch-tagged output logs. The ESKF state and covariance were not reset.

The validated input, concrete run configs, overlay source snapshot, raw runs, analysis CSVs and figures are retained in `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12_mapb_closed_loop_2026-12-16/`. Do not treat the single runs as repeatability-qualified. `evaluation/analyze_closed_loop.py` explicitly excludes the branch-sensitive Euler diagnostic from live-match yaw scoring and writes exact Header identity audits; nearest-time matches are never promoted to observation identity.
