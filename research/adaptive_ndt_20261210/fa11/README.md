# FA11 reproducibility

FA11 replays the native C++ ESKF continuously while substituting only the 6DoF poses for the 785 qualified FA9 Map-A/Map-B scan pairs. The original covariance and quality fields stay fixed. A native shadow estimator shares the same event stream and history with the primary estimator. This is a fixed-observation transfer experiment, not map-dependent closed loop.

## Source and outputs

- Instrumentation: `include/eskf_localizer/eskf_node.hpp`, `src/eskf_node.cpp` (same-process pose-pair injection, shadow estimate/event tracing, and pair qualification).
- Pair builder: `evaluation/build_pose_pairs.py` validates the FA9 heldout manifest against both probe result sets and writes a unique Header/observation pair table.
- Evaluator: `evaluation/summarize_transfer.py` aligns native state Estimate Headers to GT, converts the stored IMU-origin state to base_link once, and produces per-frame, per-event, 50 m segment statistics and figures.
- Finalizer: `evaluation/finalize_fa11.py` derives qualification, report, summary table and checksums from the structured run records.
- Replay configurations: `research/replay_test_runner/fa11_map_pair.example.yaml` and `fa11_no_lidar.example.yaml`; both use the unified replay runner.

External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/`.

## Reproduction outline

Use the exact source manifests and frozen pair table recorded in the external `manifest.json`. Build the research repository into the external archive's isolated build directory, source the ROS 2 Jazzy environment and the native project dependencies, and put that build's library directory first in `LD_LIBRARY_PATH`. Do not use a different Map-B generation, GT file, event window, or pair table.

Run the unified runner from the repository root:

```bash
python3 research/replay_test_runner/replay_test_runner.py \
  research/replay_test_runner/fa11_map_pair.example.yaml \
  --output /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/run_fixed_pose_ab_final
```

The saved configuration inherits the qualified SIM-0 initialization input and warmup contract. The recorded experiment continued from initialization through 395.5 simulated seconds in a single playback; it did not launch a separate full-bag replay for each arm. Run the no-LiDAR reference separately only when its prediction comparison is needed:

```bash
python3 research/replay_test_runner/replay_test_runner.py \
  research/replay_test_runner/fa11_no_lidar.example.yaml \
  --output /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/run_no_lidar
```

Rebuild derived tables from the captured native traces with the exact arguments preserved in the archive command log, then run `evaluation/finalize_fa11.py`. No GT pose enters the map-pose replacement or ESKF update.

## Qualification boundaries

- The primary F1/F2 intervention has exact same-process initial scan prior/P and 785/785 pose substitutions per branch; 4 non-paired original LiDAR messages pass through unchanged.
- F3 receives matching source topic counts but reaches native LOST and lacks one paired completion detail, so it is a limited prediction reference.
- F0 archive's `stamp_ns` was not requalified as the physical Estimate Header.
- The 785-frame heldout test uses another SIM-0 lap Map-B, under shared simulated GT/TF/sensor assumptions.
- No map-dependent Seed feedback loop, independent physical map, or real-vehicle validation is claimed.
