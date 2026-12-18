# FA7-R reproduction entry

This study requalifies the SIM-1 motion input contract, scores the archived SIM-1 NDT matches by Scan Header, tests UDF directional steps on the same 40 frozen FA7 frames, and checks repeated-bend Seed sensitivity.

The full rosbag/MCAP, maps, frame caches, per-frame evidence, and checksums live under:

`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/`

Run order (ROS Python dependencies are required for the bag readers):

```sh
python3 research/adaptive_ndt_20261210/fa7r/evaluation/motion_contract_audit.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/full_sim1_ndt_cross_lap.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/udf_direction_decomposition.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/repeated_bend_seed_perturbation.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/signed_surface_residuals.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/finalize_fa7r.py
python3 research/adaptive_ndt_20261210/fa7r/evaluation/finalize_fa7r_report.py
python3 -m unittest discover -s research/adaptive_ndt_20261210/fa7r/tests -v
```

`finalize_fa7r_report.py` rebuilds the lap-phase recurrence table, qualification report, gate JSON, phase report, and SHA256 list from structured results. Historical FA7 M-A/M-B numbers that used the production 1.557m lever arm are superseded; the valid SIM-1 lever arm is 3.157m, confirmed by the SIM xacro, raw bag TF, run YAML, and runtime log.
