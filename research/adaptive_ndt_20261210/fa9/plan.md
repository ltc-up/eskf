# FA9 preregistered plan

Date: 2026-12-16. Branch: `codex/fa8-spatial-bias-limit`; starting revision: `3899af436b98d1c04216a8601868bab91d5e9d9c`.

## Questions and gates

1. Recompute FA8's 36 requested horizons per arm from synchronized native/shadow state rows. Confirm `state_stamp_s0` semantics and compare independently interpolated traces against paired interpolation on the shared native Estimate Header. Report timestamp spacing, brackets, and change in the M-D lateral error comparison. No replay.
2. Audit the recorded map provenance and exact sensor/map coordinate contracts. Record whether FAST-LIO2/PGO provenance is directly documented. Map-A is the hashed archived `yas_north_0911.pcd`; Map-B may use only a held-out SIM-0 acquisition interval distinct from scored scans. Do not synthesize per-point times or call GT-accumulated Map-B an independent physical oracle.
3. If scan messages can be matched to frozen NDT Scan Headers under the recorded three-LiDAR synchronizer (10 ms epsilon), reconstruct the base_link source from the same three raw clouds and checked extrinsics, retaining source identity and timing. If not, classify affected frames `NOT_RUN` rather than silently substituting clouds.
4. Map-B build interval: last approximately one route recurrence, relative GT Header time `[395.5, 472.0)` seconds. The scored held-out interval is the prior recurrence `[316.4, 395.5)` seconds. Fixed target frames include first stationary scan, 85.8 s straight, 107 s bend, 118.6 s bend, 145.3 s bend, and 197.7 s repeat visit; 118.6/197.7 are one physical bend and count once for scene diversity. Never select or tune frames from candidate error.
5. For a qualified small sample, compare Map-A and Map-B using the same native NDT-OMP DIRECT7 implementation, source, 0.8 m source/target voxel filtering, 5000-point deterministic cap, 1.5 m resolution, 0.2 step, 0.01 transformation epsilon, 35 maximum iterations, and unchanged first-consumed Seed. First compare exact single-pose output against the recorded baseline under Map-A. GT-initialized matches are offline basin diagnostics only.

## Limits frozen before results

- GT is used only to build Map-B on its declared build interval and to score held-out frames; it is not used to fit any transform from the validation interval.
- The source data have no reliable point acquisition times. Scan-internal deskew is prohibited; Map-B and any reproduced Source may retain motion distortion.
- Same Header trajectory and three LiDARs are not independent physical truth. Map-B measures the consequence of this run's GT/TF/scan accumulation, not real static-map accuracy.
- A full held-out recurrence is attempted only if source reconstruction, Map-B coverage, and exact NDT Map-A replay first qualify. If exact Source or NDT runtime artifacts cannot be recovered, report the specific missing identity and stop at small-sample diagnosis.
- No changes to production map, NDT target defaults, ESKF, Q/R, UDF, CUDA, or source filters. No ROS initialization replay is required for offline map construction/alignment.

## Outputs

External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/`. Store input manifest, map source/audit, shadow timebase audit, Map-B builder, PCDs, alignments, plots, gate JSON, report, negative results, and SHA256 list. Keep reusable scripts and concise results in this repository.

## Execution amendment (recorded before interpreting corrected map results)

- The pre-registered later build interval `[395.5,472.0)` did not spatially cover the held-out route `[316.4,395.5)`. It was rejected from GT route-position coverage alone before examining candidate localization errors. The adjacent preceding traversal `[237.3,316.4)` was selected as the Map-B build interval. This is a repeated physical route pass, not an independent track.
- The first Map-B implementation used world-origin floor bins while production Map-A used PCL `VoxelGrid`; those comparisons are retained as `INVALID_VOXEL_PHASE_CONFOUNDED`. Map-B is now kept raw through construction and then sent through the same PCL 0.8 m filter implementation as raw Map-A. Different input bounds still imply PCL's natural per-cloud grid phase.
- Map-A bytes in the corrected map preparation are identical to the earlier PCL result (same whole-map and ROI SHA256); corrected NDT comparisons therefore change only Map-B data relative to the qualified Map-A control.
- Static repeated-frame NDT results using GT as the per-frame initial pose are offline basin diagnostics. The separate `stationary` sentinel uses the archived matching Seed record and is reported independently.
