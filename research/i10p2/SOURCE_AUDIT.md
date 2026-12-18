# I10-P2 source and runtime audit

## Repository and boundary

- External ESKF repository: `/home/ltc/flyagle/eskf_localizer`, branch `codex/i10p2-gicp-validation`, starting baseline `1eaf08e`.
- Production auto-eagle underlay: `/home/ltc/flyagle/auto-eagle`, starting commit `dfea8809`, branch `eskf_test`. Its numerous pre-existing modifications were inspected and left untouched. Runtime/build uses this tree only as a dependency underlay; ESKF and research `lidar_ndt` resolve from the external Release overlay.
- Release/install/log data live under `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05/`; the source raw Loop8 bag and `map_1224.pcd` were referenced in place and not copied.

## Findings and corrections

1. The standalone NDT launch did not explicitly forward `config_file`, `log_dir`, `publish_atomic_match`, or `atomic_match_topic` to the composable node. YAML and ROS parameters were separate paths. The launch now declares and forwards all four, and the unified full-stack launch explicitly sets `publish_atomic_match=true` and `/localization/lidar_match`.
2. `NDTComponent::LidarInit()` queried the selected backend for atomic-publisher diagnostics before constructing `NDTProcess`; it now constructs the process before reading/publishing the identity. This avoids a null dereference and confirms the actual configured backend at startup.
3. CUDA-NDT constructor and fixed-target setup silently fell back to CPU NDT-OMP on failure. They now throw a backend-specific error, so a failed CUDA candidate cannot be silently counted as CPU or as an observation-less CUDA run.
4. Atomic message `backend` used to be overwritten with `cuda_ndt_pcl_fit` when optional Fitness was computed. This mixed score availability with the selected registration backend. Fitness remains represented by its own availability/value fields; the candidate backend remains stable.
5. Live G1 exposed one more identity inconsistency: successful small_gicp results reported internal label `small_gicp_gicp`, while early failures reported selected label `small_gicp`. `NDTProcess` now normalizes the emitted backend field to the configured selected backend on every align result. This is metadata-only and was Release rebuilt/tested before G2.

## Runtime contracts observed

- The run script verified `ros2 pkg prefix eskf_localizer` resolves to the archive `install/eskf` prefix and `lidar_ndt` resolves to `install/frontend_gicp`. The `NDTComponent` plugin came from that overlay. The production underlay was not built or modified.
- The graph check found one `/localization/lidar_match` publisher and one ESKF subscriber, both using `eskf_localizer/msg/LidarMatch`. ESKF uses the atomic topic and does not subscribe to legacy `/localization/ndt_pose`; the latter remains published for comparison.
- At runtime each candidate used the same `calibrated_fixed` ESKF config (XYZ variance 0.25 m², attitude standard deviation 1°, `hard_gate`, fixed reference gate, adaptive R/direction weights/subspace disabled, GNSS online fusion off). `/localization/eskf/seed_odom` is configured as the registration Seed input. Profiles record each source scan Header and actual Seed Header; G0's median `seed_dt_ms` was about −1.44 ms, P99 about +4.84 ms under the profiler convention.
- The full-stack launch starts the ESKF, AHRS, robot state publisher, VectorNav converter, NDT component, CUDA Deskew, pose estimator, and base observer. It omits GlobalInit. The runner reads a production kinematic pose at the live simulated start clock, publishes one `/initialpose3d`, waits for `ESKF_INITIALIZED`, and sends one persistent `/trigger_node` activation.
- Deskew output is consumed as the configured lidar fusion cloud in `base_link`; matched pose and `LidarMatch.pose` are in `map`. The map-to-base Seed is taken from the external ESKF topic. G0 profiles show the Seed Header remains within milliseconds of the scan Header. No extra lever-arm transform is applied in the ESKF observation path.
- The hashed `map_1224.pcd` contains 55,645,991 input points; the CUDA-NDT startup downsample/profile reported 779,317 full-map points and a local target near 77k points. G0 selected CUDA-NDT throughout. The boundary-derived `yas_north` centerline is ~2,998 m; the separate planner ENU CSV has incompatible extent/elevation and was not used.

## Candidate result caveats

- G0's first full run predates the two backend-name corrections. Profiler rows and startup configuration consistently show `cuda_ndt`; the atomic `backend` labels alternated with optional PCL Fitness availability. The corrected code changes only label semantics, not pose, gates, R, or solver behavior, so G0 remains a valid algorithm baseline with a documented metadata caveat.
- G1 uses native small_gicp's Mahalanobis sum in its native score field. It does not expose a comparable normalized Euclidean Fitness. FAR CUDA-GICP exports its own residual/objective. Neither value is comparable to CUDA-NDT PCL Fitness, and none establishes absolute match correctness.
- During G1, a severe state divergence and loss of map support were observed before a complete first lap. Its partial MCAP is retained; it is not a valid completed-candidate result. See `FIRST_LAP_RESULTS.md` and the run-level `FIRST_FAILURE.md`.

## Build/test evidence

All Release build trees and installed overlays are on the external volume. The initial phase Release sweep built ESKF, lidar experimental libraries, frontend with GICP enabled/disabled, and CPU-only lidar; ESKF tests were 5/5, lidar CUDA/synthetic tests 2/2, GICP frontend tests 5/5, default frontend tests passed, and CPU-only lidar test 1/1. FAR CUDA synthetic memory tests under Compute Sanitizer reported no errors/leaks. After the final backend identity normalization, `frontend_gicp` Release rebuild/install and all five CTest targets passed again. These are compile/interface/unit results, not real-data convergence or real-time qualification.
