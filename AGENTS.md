# ESKF research rules

## Start, resume and avoid duplicate work

- Read this file at task start, after context compaction/resumption, after switching branches, and before a replay. Check the current branch, HEAD and dirty state. Reopen the current run's config, preflight and last passed/failed gate; a summary or previous run's PASS is not authority to launch again.
- Start with `docs/RESEARCH_INDEX.md`, the runner/config/tests and relevant Git history across branches (e.g. `git log --all -- <path>` or `git log --all -S'<symbol>'`). Follow references to manifests, logs, raw artifacts and negative results. Do not define coverage by a fixed FA phase list. Note the prior evidence and the remaining question in the existing run manifest, not a new prose report.
- Prefer: reuse a result → recompute offline from archived data → reuse qualified inputs/tools → run only the missing condition and window → extend infrastructure only for a demonstrated gap. Before a new run, name the isolated change, frozen controls, expected new evidence, stop criterion and decision gate. Do not rerun to regenerate plots/reports or repeat unchanged initialization qualification.
- Use only `/home/ltc/flyagle/eskf_localizer` and ordinary `git switch`. No worktrees, clones or copied projects. Preserve user changes and historical evidence; do not push without approval or modify `auto-eagle` / `auto-eagle-main`.
- Keep data and experiments in `/media/ltc/新加卷/autoeagle/eskf_data/{maps,bags,datasets,experiments,archive}` and builds in `/media/ltc/新加卷/autoeagle/eskf_build`. Check the real mount before writing; sandbox denial is not a read-only diagnosis. Do not remount/repair or move large outputs to the system disk. Keep bags, maps, telemetry and builds out of Git. Use canonical paths under eskf_data in runnable configs; use experiments/README.md for navigation instead of recreating top-level symlinks. Keep recorded paths in immutable archived logs and manifests as execution evidence.

## Hard gates before playback

- Reuse `research/replay_test_runner/replay_test_runner.py`, its preflight and versioned configurations. No alternate player/init adapter for new runs, manual `ros2 topic pub` initialization, fixed sleeps as eligibility checks, fabricated Header times, or loosened production freshness/acceptance gates. Use `eskf_build/eskf-workspace` to build and verify the current overlay; never source a production or historical ESKF install as a substitute.
- Before spawning the player, verify the actual input (raw versus certified barrier bag, SHA256/identity, topic/types and intended window), launch and effective parameter paths/values, message dependencies, resolved packages and process executable/libraries, and the expected output/trace settings. Validate the discovered nodes, remappings, types/QoS and services. For composed nodes, qualify the container and the libraries it actually loaded. A YAML declaration, package prefix alone, or successful build is not evidence that the running stack used it.
- Verify the selected dataset domain, sensor frames/TF, reference point/lever arms, deskew/timestamp/Source settings and effective map identity. SIM input uses SIM fusion, extrinsics and timing; real-vehicle input uses its qualified real chain. Check runtime-loaded or compiled-in config paths when launch arguments do not control them. Do not start `global_init` without an explicit request. Keep CycloneDDS domains in 0–232.
- A static certificate may be reused only when its identity, relevant inputs, window, policy and dependencies match; do not re-create the same barrier bag or regenerate unchanged evidence. Freshly verify process identity, applied parameters, graph and clock every run. Do not mark an unobservable runtime value as checked: use independent runtime evidence or stop if it is a required condition. Any failed hard gate stops before further playback; record the first failure and repair the existing entry point.

## Initialization, execution and evidence

- Declare a bounded pre-init warmup and post-init window. Keep MCAP record time, message Header, ROS `/clock` and state physical time distinct. Use the bag's single clock with `use_sim_time=true`; a derived input must preserve payloads/Headers and document any record-time shift. Check fresh sensor history, a matched initialization topic and native acceptance (`ESKF_INITIALIZED` for ESKF) before resuming. Where native activation needs live freshness, use the runner's bounded activation check immediately after resume and require actual publication before scoring; an accepted service call alone is not enough. Allow qualified Wheel initialization while Kistler is unavailable; retain all Kistler gates. Never expand a failed short gate into a full replay.
- Declare the mode in advance. `STRICT_REGRESSION` requires three independent runs, event-order checks and the original 1e-6 threshold; completed nondeterminism is not a missing run. `DIAGNOSTIC` may use one complete run, not claim production/performance validation. `PERFORMANCE_VALIDATION` requires independent repeats and preregistered accuracy/variability. Distinguish hard-gate `NOT_RUN`, incomplete execution, completed nondeterminism, diagnostic evidence and algorithm NO-GO.
- Require the intended window, delivery counts, output schema and sample coverage before reporting completion. Align comparisons by actual physical time and the same coordinate reference; do not substitute ROS `now()`, CSV row order or unqualified nearest samples for state timestamps. Record observation identity, acceptance/rejection and the earliest divergence in machine-readable artifacts. Saved outputs support offline reanalysis; never rewrite historical reports to mask qualification failures.
- Turn demonstrated, recurring failures into a test, a runner preflight check, or one durable rule here. Keep commands, identities and effective configs in existing manifests. Update existing index/docs only for durable findings or blockers; no duplicate runners, scripts or per-step Markdown.

### Hard-Gate Failure Recovery

- A failed preflight or runtime qualification gate is a blocker to execution, not a reason to end the task. Identify the first failing dependency and repair the existing configuration, build, runner or input reference whenever the repair is within scope.
- Distinguish environment-access failures from actual filesystem state. If sandbox permissions prevent verification, use available host-level privileges to inspect the real mount and perform a bounded write probe. Never infer read-only status from sandbox errors alone.
- For stale binaries, missing compiled-in paths, invalid map references or outdated runner configurations, trace the actual dependency chain. Prefer rebuilding the affected component in the designated research overlay and migrating existing configurations to the current schema. Never bypass runtime qualification by weakening checks or silently substituting inputs.
- After each repair, rerun the relevant preflight checks and verify the actual resolved executable, loaded libraries, effective configuration, input identity and runtime graph. A successful build or corrected YAML alone is insufficient.
- Continue repairing independent blockers in the same task. Stop only when all required gates pass, an external dependency genuinely prevents repair, or further work would require an explicitly prohibited action. Record unresolved blockers with their exact evidence and the next repair action.
## 实验执行方式与效率原则

本节更新前文关于强制使用 runner、初始化发布方式和自动化门的规定。runner 是辅助工具；允许使用 tmux 九宫格、独立终端及手动 ROS 启动，优先复用成功的命令、节点顺序和初始化流程。runner 连续因自身问题阻塞时，切换手动流程；不要为满足 runner 反复修改工具、增加资格门或重写功能。

启动前集中核对实际生效的配置、TF、外参、地图、程序、话题和 QoS。修复影响定位正确性或数据完整性的错误。辅助脚本错误、占位符比较错误和非必要计数差异本身不阻断运行。准备在实际启动条件满足时结束。

静止阶段可按正常 ROS 流程发布包内有效初值，保留原始 Header。初始化不要求固定到达时刻或固定消息数，但必须观察到 ESKF 实际接受并激活。保留定位所需的数据质量、时间新鲜度和状态机条件。静态预检只证明准备状态，验收依据是实际运行和数据产出。

- P0：实际定位配置正确、初始化成功、完整数据进入系统。
- P1：必要的运行状态、频率、延迟和轨迹记录。
- P2：离线精度分析和实验归档。
- P3：无关的工具重构、额外自动化及历史审计。不得用 P3 延迟 P0。

唯一工作树、统一外置构建与数据目录、代码与数据分离、生产默认参数保护、运行可追溯和禁止自动推送的规则继续适用。

跨车辆版本先按原包 TF 和输出参考点选择杆臂，参见 docs/adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md 的 FA16。复用归档配置须先解析 YAML，再核对所有实际展开的轨迹路径位于本次新目录且未占用，避免启动时截断旧文件。
