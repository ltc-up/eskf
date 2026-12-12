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

- After sourcing `/home/ltc/flyagle/auto-eagle/install/setup.bash`, the production
  `install/eskf_localizer/lib/libeskf_core.so` precedes the local build on
  `LD_LIBRARY_PATH` and shadows it at runtime. Export the active build directory
  first, e.g. `export LD_LIBRARY_PATH="<build-dir>:$LD_LIBRARY_PATH"`, before running
  any test or replay binary. Otherwise gtest binaries may report undefined symbols
  or crash at random from an ABI-mismatched library, which is not a code defect.

## Bag replay and map identity

- Before **every** ROS node or launch startup for an experiment, inspect the
  exact YAML files that the processes will actually load (including compile-time
  bound configs and dependent sensor/fusion configs). Verify that topic names,
  message types/QoS where configured, frames, backend selection, map paths, and
  experiment-specific parameters match the bag and the experiment contract.
  YAML files may be changed in the research workspace or isolated overlay when
  needed to match the experiment; never silently edit production defaults. Save
  the effective YAML with the run, record its path and SHA-256 in the manifest,
  and record the topic/config preflight result before starting nodes. Do not rely
  only on parameter names, comments, launch arguments, or a prior run's config;
  verify the runtime binding and startup logs as well.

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
- For ordinary tests and replays, initialize the ESKF by publishing a pose with
  `ros2 topic pub` to its configured initial-pose topic. Use a suitable recorded
  EKF pose from the input package/bag. If initialization needs sensor history,
  start the bag and pre-roll only until required velocity and IMU candidates are
  available; then publish once with a stamp in the active replay clock domain
  before continuing the same playback. Never use a host wall-clock stamp for a
  bag replay. Match the subscriber's
  QoS exactly (including reliability, durability, and history depth) and wait for
  a matched subscription before publishing once. Do not start the `global_init`
  module unless the user explicitly asks for it; it performs global map
  initialization and is not the default ESKF initializer. If `global_init` is
  explicitly used, verify its effective map path and identity independently,
  just as for every matching node.
- Use the established ESKF/NDT manual startup order instead of re-deriving it
  from source on every run: start the LiDAR pose/deskew and NDT matching nodes,
  then `base_observer_node`; publish the initial pose once; only after that
  publication call the ESKF trigger; then start or resume bag playback. If the
  initialization requires sensor history, perform a short bag pre-roll before
  publishing and continue the same player afterward. Do not
  run the trigger before the initial-pose publication. Confirm the ESKF reports
  initialization and active output, and that the LiDAR match publisher and map
  are ready, before treating the replay as valid. `mode-eskf-ndt.sh` is the
  reference for the sensor-mode, trigger, and observer-selection operations;
  keep the required initial-pose publication ahead of the trigger. Use the
  existing `rosbag_play.sh` helper when its topic list and timing options fit the
  replay, and ensure it publishes `/clock` with `use_sim_time=true`.
- For the normal Wheel-to-Kistler startup handover, allow the validated Wheel
  velocity to seed initialization while Kistler status is invalid. Keep the
  normal Kistler validity checks active; its measurements may take over only
  after status and timestamp checks pass. Do not wait for Kistler validity
  before sending the initial pose when Wheel initialization is available.
