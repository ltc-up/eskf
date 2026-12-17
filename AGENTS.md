# ESKF research rules

## Start and store

- Read this file before work. Check `git status --short --branch`, current HEAD, existing code/tests, and `docs/RESEARCH_INDEX.md`. Look in prior Git branches for solved problems, frozen configurations and NO-GO findings before proposing another run.
- The only development checkout is `/home/ltc/flyagle/eskf_localizer`. Use ordinary `git switch`; do not create worktrees, clones or copied project directories. Preserve user changes. Commit useful research code, configuration and tests locally; never push without approval. Leave `auto-eagle` and `auto-eagle-main` untouched.
- On the new volume, use `/media/ltc/新加卷/autoeagle/eskf_data/{maps,bags,datasets,experiments,archive}` for data and experiments, and `/media/ltc/新加卷/autoeagle/eskf_build/{build,install,log}` for current builds. Keep MCAP, PCD, telemetry and build output out of Git. Historical aliases and frozen artifacts are evidence, not active workspaces. New results should be commits plus CSV/JSON, manifests and raw output; update existing docs only for durable conclusions or blockers.
- Check the actual mounted volume before writing. Sandbox denial is not proof the disk is read-only: check host `findmnt` and a scoped write when needed. Never force a remount or repair, or fall back to storing large outputs on the system disk or in `/tmp`.

## Build and verify

- Use `bash '/media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace' build` and its `verify`/verified execution mode. Check source commit, build configuration, message interfaces and dependency fingerprints before reuse. Do not source a stale or unqualified install, including previous research or production ESKF overlays. Check `ros2 pkg prefix`, prefix order and `ldd`, not just the compiler exit status.

## Replay contract

- Reuse `research/replay_test_runner/replay_test_runner.py` for initialization and offline replay. Reuse existing configs and preflight; don't reimplement timing, inject initialization manually, add fixed sleeps, relax freshness, or silently change experiment protocols. Establish an explicit pre-init warmup and post-init window. Keep MCAP record time, message Header and ROS `/clock` separate; use the same bag's single clock and `use_sim_time=true`. Do not retag Headers. A deterministic derived bag needs a source hash, documented record-time change and payload/Header preservation.
- Before playback, log effective input and map hashes, fusion/matcher/estimator identities, resolved package prefixes/YAML, extrinsics, deskew/time/Source policy, expected topic/QoS and window. SIM bags must use SIM packages, extrinsics and parameters; no real-car overrides. Qualify the map named by the actual binary (some paths are compiled in). Do not start `global_init` without an explicit request. Keep CycloneDDS domains in 0–232.
- Require discovery, matched QoS, single clock and fresh sensor history before native initialization. Verify `ESKF_INITIALIZED` and active output before continuous playback, then verify delivery counts and completion. Allow qualified Wheel initialization before Kistler is ready; keep Kistler status/time gates. Hard entry or delivery failure is `NOT_RUN`; never bypass it or extend a failed short run to a full bag.
- Declare mode in advance: `STRICT_REGRESSION` needs three independent runs, event-order checks and original 1e-6 criterion; a completed mismatch is `COMPLETED_NONDETERMINISTIC`. `DIAGNOSTIC` may use one complete run and must disclose nondeterminism; `PERFORMANCE_VALIDATION` requires repeats and preregistered accuracy/variability analysis. Do not claim performance evidence from a diagnostic.
