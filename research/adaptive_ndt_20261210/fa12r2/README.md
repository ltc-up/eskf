# FA12-R2 simulator-only baseline and Map-B closed-loop validation

All runtime arms in this phase use the SIM-1 simulator sensor archive and only
`research/sim1/{lidar_fusion_sim.yaml,ndt_sim.yaml,eskf_sim.yaml}` as physical
configuration sources. The FA12 real-car `lidar_fusion_undistorition_v1`
configuration is excluded from every simulator launch. Its 50 ms timestamp
fallback is audited separately with source-level regression coverage.

The runner is the repository-wide `research/replay_test_runner/replay_test_runner.py`.
See the external phase archive for immutable input identities, generated
run configs, qualification reports, and experiment outputs.
