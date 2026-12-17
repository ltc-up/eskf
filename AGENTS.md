# Research Engineering Rules

These rules apply to every research phase in this repository.

## Storage and permissions

- Store all large experiment data, MCAP files, build artifacts, replay logs, and research archives under `/media/ltc/新加卷/autoeagle/`. Do not move large data to the Ubuntu system disk or `/tmp` because of a sandbox permission failure.
- At the start of each session, check external-volume access. If the sandbox reports read-only access or a write fails, do not infer that the host filesystem is read-only. Request host-side execution permission, check the actual mount with `findmnt`, and perform a minimal uniquely named temporary-file create/read/delete test under the volume.
- If the host can write and only the sandbox is restricted, request the necessary elevated execution permission for builds, data writes, and replays; do not wait for the user to repeat the request. Where supported, request a narrow, reusable command-prefix authorization that matches the work.
- Do not force a remount or attempt filesystem repair. Report a blocker and request user action only after confirming the host filesystem is read-only, an NTFS/filesystem error exists, or a required operation needs user-provided `sudo` privileges.

## Repository boundaries and research records

- Maintain research code in `/home/ltc/flyagle/eskf_localizer`. Keep the production repository `/home/ltc/flyagle/auto-eagle` read-only and do not modify unrelated workspace files.
- Archive phase-specific experiment outputs under `/media/ltc/新加卷/autoeagle/<phase>/`; keep reusable source, configuration, tests, scripts, and concise phase conclusions in this repository.
- Preserve existing user changes. Make local Git commits when requested by the phase; do not push automatically.
- Record recurring environment, permission, and build issues together with reusable fixes in this file or the appropriate engineering document. Keep `AGENTS.md` limited to durable execution rules; put phase-specific methods, results, and decisions in the matching `RESULTS` document.
- Before proposing or starting a research phase, search `docs/RESEARCH_INDEX.md`, the linked phase reports, and their structured evidence for prior work on the same question. Reuse confirmed results and explicit NO-GO decisions; do not repeat bag audits, replays, or rejected candidate tests unless a named evidence gap requires a specific new conclusion. Update the index whenever a phase adds a durable result, NO-GO decision, evidence location, or unresolved item.

## Build and test

- Use this repository's original checkout and ordinary `git switch` for FA
  stages. Do not create another checkout or worktree without explicit approval
  for parallel development. Read the active branch's instructions before any
  experiment. Old worktrees, reproduction configs and archived source snapshots
  are evidence, not active source or reusable build trees.
- Build ESKF from the original checkout with
  `bash '/media/ltc/新加卷/autoeagle/eskf_ws/eskf-workspace' build`.
  It isolates build/install/log by Git revision and dependency fingerprint.
  Use its `verify` gate before sourcing an ESKF overlay; do not reuse historical
  phase caches or source a production ESKF overlay by default.

- After sourcing `/home/ltc/flyagle/auto-eagle/install/setup.bash`, the production
  `install/eskf_localizer/lib/libeskf_core.so` precedes the local build on
  `LD_LIBRARY_PATH` and shadows it at runtime. Export the active build directory
  first, e.g. `export LD_LIBRARY_PATH="<build-dir>:$LD_LIBRARY_PATH"`, before running
  any test or replay binary. Otherwise gtest binaries may report undefined symbols
  or crash at random from an ABI-mismatched library, which is not a code defect.

## Bag replay and map identity

- All offline experiments involving `/initialpose3d`, NDT initialization, or ESKF
  initialization MUST use `research/replay_test_runner/replay_test_runner.py`.
  Experiment-specific scripts may provide only the input bag, parameter/config
  file, initialization event selection, and output directory; they must not
  reimplement playback timing or initialization delivery.
- Never publish `/initialpose3d` with `ros2 topic pub`, inject an initialization
  message from a one-off helper, add fixed sleeps as readiness gates, or change
  playback rate interactively to make initialization pass. Historical scripts
  that do so are archival evidence only and are not valid replay entry points.
- Keep MCAP record time, each message's Header time, and ROS `/clock` time as
  separate values in preflight and run reports. Do not rewrite Headers, fabricate
  current timestamps, relax production freshness limits, or disable
  `use_sim_time` to bypass initialization checks. A derived bag is allowed only
  when created by a documented deterministic preparation step; retain the source
  bag read-only and record source hashes, payload/header preservation, and the
  exact record-time transformation.
- Before playback, the unified runner must verify node discovery, expected
  subscriptions and QoS compatibility, use of simulated time, absence of a
  competing `/clock` publisher, and a single controlled clock source. It must
  hold playback at the initialization boundary, verify the required sensor
  history and time ordering, then confirm native ESKF initialization through
  the state/diagnostic output and the native `ESKF_INITIALIZED` event before
  resuming continuous playback. Message publication, DDS delivery, and
  `ros2 topic echo` output alone do not qualify as acceptance.
- Any failed preflight, discovery, QoS, time, initialization, or completeness
  gate stops that run immediately and records `NOT RUN` with the concrete reason.
  Do not bypass production state-machine behavior or treat partial output as a
  completed replay.
- Every initialization replay must declare both a pre-initialization warmup
  duration and a post-initialization duration. Copy and play only this interval,
  including its necessary original `/clock` ticks. Check per-topic minimum
  history counts and Header freshness in the selected warmup. A short-window
  failure must remain `NOT RUN`; never fall back to the remainder of the source
  bag to make an initialization test pass.
- Declare the replay experiment mode before execution. `STRICT_REGRESSION` is
  the runner's deterministic regression suite: at least three independent runs,
  the existing event-order checks, and the original 1e-6 numerical criterion.
  `DIAGNOSTIC` permits one complete ROS 2 closed-loop run; record asynchronous
  event-order and trajectory differences without treating them as a configuration
  failure. `PERFORMANCE_VALIDATION` requires independent repetitions and a
  preregistered accuracy and variability analysis. A diagnostic run cannot be
  reported as performance validation. Completed runs that fail deterministic
  comparison are `COMPLETED_NONDETERMINISTIC`; `NOT_RUN` is reserved for work
  that did not execute or failed a hard input, time, initialization, or delivery
  gate. Preserve historic reports unchanged and add a separate reinterpretation.
  Future initialization experiments must reuse this runner; update its
  config/test coverage rather than creating another timing path.
- Replay raw recorded sensor bags with ROS `use_sim_time=true` and a `/clock`
  derived from that same bag. Header stamps can differ substantially from host
  wall time; wall-time replay can make Wheel and Deskew data appear stale and
  produce a run with no valid fusion. Verify clock advancement and sensor freshness
  in startup logs before treating any replay as valid.
- When using `rmw_cyclonedds_cpp`, keep `ROS_DOMAIN_ID` within the supported
  range `[0, 232]`; larger values overflow CycloneDDS UDP port calculations and
  prevent participants from creating sockets. Use a checked, isolated domain
  (for example 188, 191, or 192), and include the range check in replay
  preflight rather than discovering it during playback.
- Before every run that starts a matching node, verify the effective map path and
  map identity (at minimum the configured path and file existence; record a hash
  or frozen map identity for research comparisons). Do not assume a launch
  `config_file` argument takes effect: some NDT-OMP components compile the YAML
  path into the binary. When needed, build an isolated source copy under the
  external research volume, change only its configuration-path binding, keep the
  matcher algorithm unchanged, and verify the runtime log reports the intended
  map before replay begins.
- Before **every** experiment run, write and inspect a run-specific effective
  configuration audit covering the selected bag identity, fusion package and
  YAML, all sensor extrinsics, time/deskew policy, matcher package/build and
  effective map, source preprocessing, estimator package/build, estimator YAML,
  `use_sim_time`, QoS overrides, and output window. Record resolved ROS package
  prefixes and relevant file hashes in the run manifest. Never infer that a
  previous run's configuration is still active after sourcing another overlay.
  Select simulation or real-car configuration solely from the experiment input
  contract; simulation bags must use the matching simulator fusion package,
  simulator extrinsics, and simulator estimator/matcher parameters. Do not mix
  real-car packages or parameters into simulator experiments (or vice versa).
- Do not start the `global_init` module unless the user explicitly asks for it;
  it performs global map initialization and is not the default ESKF initializer.
  If explicitly used, configure and qualify it through the unified replay
  runner, including its effective map path and identity.
- For the normal Wheel-to-Kistler startup handover, allow the validated Wheel
  velocity to seed initialization while Kistler status is invalid. Keep the
  normal Kistler validity checks active; its measurements may take over only
  after status and timestamp checks pass. Do not wait for Kistler validity
  before sending the initial pose when Wheel initialization is available.
