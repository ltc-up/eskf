# Deterministic ROS 2 replay qualification

Use `replay_test_runner.py CONFIG --output DIR --runs 3` for any offline run
that delivers `/initialpose3d`, an NDT initialization event, or ESKF startup.
Run it after sourcing ROS Jazzy and the exact message/node overlays recorded in
the config. Each run uses a separate checked CycloneDDS domain and output folder.

The default config selects a bag-embedded initialization event and the exact topic list;
the initialization payload is not synthesized or modified. The real-vehicle
`topic_pub` mode is reserved for a pose payload copied from a pinned source topic
and Header in that same bag. The runner rechecks the source CDR hash, waits for
the bounded `/clock`/Header window, then invokes `ros2 topic pub` with the exact
message and records the publisher endpoint and QoS. Preflight separately
checks MCAP record time, Header time, the original `/clock` payload, initialization
frame and QoS, and sensor Header recency. It creates a separate, hash-recorded
derived bag that preserves all CDR payloads and sensor/clock record times while
moving only the initialization event's MCAP record time to the second original
`/clock` record whose payload time is at or after the unchanged Header. The
first tick is a separate earlier player event, so the runner observes the
clock barrier before it steps initialization. Rosbag2 remains the
single publisher of the recorded `/clock`. The player starts paused,
steps to the event, and resumes that same player only after the node publishes
`initialized=true` in native diagnostics and emits `ESKF_INITIALIZED` with the
exact event Header.

At pre-roll barriers, runner checks ESKF diagnostic receive counts against the
selected bag events. At EOF it checks all configured input counts, final
simulated time, result trace, and cross-run repeatability. Hard-gate failures stop the run and clean up the stack/player. Completed
nondeterministic replay is reported separately from a failed hard gate. It never changes production
freshness rules, Headers, or the state machine.

For initialization regression, set `pre_init_warmup_ns` and
`event_window_after_init_ns` to explicit short windows around the event, and
give every `required_sensor_topics` entry a positive `pre_init_min_counts`
threshold. The runner copies only that interval, checks each required Header
topic has a preceding fresh Header in it, and checks the copied payloads by
topic. A missing history sample fails preflight; there is no full-bag fallback.
The preflight and per-run reports include the selected first and last record
times, duration, and event count. The first interval is exactly
`init_record_time - pre_init_warmup_ns`; the trailing interval is exactly
`init_record_time + event_window_after_init_ns`. Topics in
`subscription_topics` (apart from the initialization topic, checked separately)
must all have a compatible publisher override and the runtime bag publisher is
checked against the discovered node subscription. Header age and the maximum
clock/Header offset are explicit production-derived configuration values.
The supplied Jazzy QoS override
offers reliable/volatile publishers for recorded inputs whose metadata is
empty. These remain compatible with production sensor-data (best-effort)
subscriptions; `--wait-for-all-acked` then verifies reliable delivery where
supported. The initialization publisher remains reliable/transient-local.

The report separates input/initialization qualification, full selected-window
playback, and multi-run repeatability. Repeatability includes exact event
identity/order, receive counts, trace timestamps, pose trajectory, and final
state; final-vector equality alone is insufficient.

The runner requires `parameter_file`, `trace_parameter_overrides`, and
`result_columns` for three-run result equality. `parameter_overrides` is intended
for explicit experiment arms; it is part of the run manifest and is never
autotuned. Trace-path overrides are output-path changes only.

## Before a new run

First follow the repository's `AGENTS.md`: search existing results across Git
branches, recompute from raw archives when possible, and identify the smallest
missing condition. Reuse a barrier certificate only for the same prepared input
and initialization contract. This does **not** reuse runtime qualification:
every arm and repetition starts by checking the actual environment again.

The current runner requires a `runtime_contract` for live execution. Older
checked-in and archived configs are reproducibility evidence: migrate a copy to
the current contract before any new execution. Do not edit old reports or call
an old runner to bypass the gate. Use the verified ESKF build interface and
source any additional message/interface dependencies in the runner's own
environment, not only inside `stack_command`.

The contract records the dataset/domain, explicit input kind and bag fingerprint, hashed
launch/YAML/map files, expected executing/mapped ELF files, and critical ROS
parameters to query from the live nodes. Set `input_kind: raw` for an input
that still needs barrier preparation, or `input_kind: prepared` with the exact
matching `prepared_input_certificate`. A directory name is not an input-kind
certificate. Use the real values for this run:
copying text from a prior audit, hashing a file that is not actually loaded, or
checking package discovery alone does not qualify the stack. If a setting is
compiled in and not a ROS parameter, use independently observable startup
evidence and stop if its effective value cannot be established.

For a static-only check, run:

```sh
python3 research/replay_test_runner/replay_test_runner.py CONFIG --output NEW_DIR --preflight-only
```

A static pass still records overall `NOT_RUN`: it starts no ROS stack or
player, creates no derived bag, and cannot certify runtime values. A live run
must independently validate the launched ESKF executable and its mapped
libraries against the qualified build, read effective parameters including the
per-run trace path, and check actual graph endpoints. For raw LiDAR, declare
`input_subscribers` for the fusion inputs, the complete NDT→ESKF interface and
native activation service, fingerprint the fusion/NDT YAML and map, and supply
observed startup log literals in `startup_log_contains`. A log token that only
says "map loaded" or gives point count cannot establish the effective path or
hash; qualify that separately if the binary does not expose it. For example,
the SIM-1 fusion binary refers to the staged
`lidar_fusion_undistorition/config/lidar_fusion_undistorition_param.yaml`;
an NDT overlay refers to its own `lidar_ndt/config/lidar_ndt_param.yaml`.
Record the absolute paths embedded in the exact loaded libraries and the bytes
reached through any archive compatibility links, not only the source template.
Declare the bag publisher's live destination node in `input_subscribers` for
each raw LiDAR topic and for any required subscription outside the ESKF node. The timestamp
for a completed trace must be `state_header_ns` rather than wall time or row
order. For analyses that need a minimum density or exact physical-time
window, declare `runtime_contract.trace_coverage` limits before running:
`min_rows`, `max_gap_ns`, `start_ns` (first state no later), and
`end_ns` (last state no earlier). A trace's existence alone does not qualify
its publish rate or coverage.

The native ESKF node may require a brief live stream after initialization to
reach its normal activation state. Do not bypass that gate or score output
before publication is confirmed. The strict contract is an engineering gate,
not a claim that the scientific comparisons, TF/reference alignment or
performance acceptance have been proved automatically.

## Configuration shape

See `sim0_regression.example.yaml`; small arm configs may use `extends` to inherit
its bag, QoS, graph and timing contract while changing only explicitly declared
experiment parameters. The launch command may use `${param_file}`
and `${run_dir}` placeholders. The supported default initialization event is a
single `/initialpose3d` message embedded in the bag. A real-vehicle `topic_pub`
initialization requires an explicitly pinned bag pose source and bounded Header
timing contract. Inputs that need a derived
sidecar event must first be created by a separately documented, hash-recorded
bag preparation step; the runner will reject a missing or ambiguous event.

`diagnostic_source_map` maps input topics to the exact source names exposed by
`/diagnostics`, allowing callback delivery to be checked rather than inferring
success from a publisher or topic echo.
