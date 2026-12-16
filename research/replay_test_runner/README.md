# Deterministic ROS 2 replay qualification

Use `replay_test_runner.py CONFIG --output DIR --runs 3` for any offline run
that delivers `/initialpose3d`, an NDT initialization event, or ESKF startup.
Run it after sourcing ROS Jazzy and the exact message/node overlays recorded in
the config. Each run uses a separate checked CycloneDDS domain and output folder.

The config selects a bag-embedded initialization event and the exact topic list;
the initialization payload is not synthesized or modified. Preflight separately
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
simulated time, result trace, and cross-run repeatability. Any failed condition
produces `NOT_RUN` and terminates both processes. It never changes production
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

## Configuration shape

See `sim0_regression.example.yaml`; small arm configs may use `extends` to inherit
its bag, QoS, graph and timing contract while changing only explicitly declared
experiment parameters. The launch command may use `${param_file}`
and `${run_dir}` placeholders. The supported default initialization event is a
single `/initialpose3d` message embedded in the bag. Inputs that need a derived
sidecar event must first be created by a separately documented, hash-recorded
bag preparation step; the runner will reject a missing or ambiguous event.

`diagnostic_source_map` maps input topics to the exact source names exposed by
`/diagnostics`, allowing callback delivery to be checked rather than inferring
success from a publisher or topic echo.
