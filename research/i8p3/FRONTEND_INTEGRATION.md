# Frontend integration needed by I8-P3

The ESKF package consumes one atomic `eskf_localizer/msg/LidarMatch` per physical NDT result. The NDT frontend must provide:

- `publish_atomic_match` (default false for compatibility) and `atomic_match_topic` launch arguments. The Loop10 runner enables the publisher and routes it to `/localization/lidar_match`.
- Populate `observation_id` from the NDT frame identifier, and publish the same pose Header used on `/localization/ndt_pose`. `backend`, `matcher_valid`, `converged`, `fitness_available`, `fitness`, `score_available`, `score`, and `correspondences_available` must retain backend-specific meaning.
- Keep CUDA PCL Fitness separate from CUDA normalized `match_score`; only publish Fitness when the PCL result is complete. Do not map the CUDA normalized score to the Fitness field.
- Honor the `ndt_log_dir` launch parameter through a runtime `log_dir` parameter so profiler CSV output goes to the run archive instead of a compile-time path.
- Continue publishing `/localization/ndt_pose` for legacy observers, while configuring the ESKF to fuse only the atomic input for the experiment.

The corresponding launch and `log_dir` source edits are in the AutoEagle frontend worktree, not this ESKF-only repository. The ESKF P3 runner, configs, analysis and conclusions are committed here; synchronize the frontend source edits in the owning AutoEagle repository separately without staging its pre-existing worktree changes.
