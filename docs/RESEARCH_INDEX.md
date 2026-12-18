## Phase FA7: spatial bias, objective complementarity and motion model checks (2026-12-15)

FA7 replays exact E1 Seed/Prior/Match/GT chains, performs same-pose NDT/UDF/G1-B gradients/profiles on 40 frozen frames, and tests 108 seed perturbations on three bends and a straight. 118.6/197.7 s are one physical bend; no non-GT online-identifiable complementarity was found, so no joint matcher was promoted. A same-origin raw map vs 0.8m ROI nearest-distance check shows representation-density effects but is not an oracle map. FA7-M verifies the production EKF planar equations and converter path; open-loop M-A/M-B shows mixed scene/horizon effects, while native 15D vy-only ablation and motion-Seed-to-NDT remain NOT_RUN. See [FA7 report](adaptive_ndt_20261210/FA7_SPATIAL_BIAS_RESULTS.md), [FA7 source](../research/adaptive_ndt_20261210/fa7/README.md), and [external archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15/REPORT.md>).

# Localization Research Index

仓库内的 `research/` 保留可复现的脚本、配置和测试，`experimental/` 保留未接入默认链路的试验源码，`docs/` 保留索引、结论和接口约定。新运行的包、点云、逐帧轨迹、日志和生成图表写入新加卷，不提交进工作树。I7/I8 的逐帧派生表、图和内存剖析已汇总到[外置历史结果及逐文件清单](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/manifest.json>)；测试夹具不按后缀清理。

I5 历史记录：[工程架构审查](history/I5_ARCHITECTURE_AUDIT.md)、[I5-Final 与 I6 对照准备](history/I5_FINAL_I6_REVIEW.md)。

较早的 IESKF、AW–BG、GICP/Koide、生产侧审计及 2026-12-10 方法参考已集中归档。见[历史研究日期索引](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/README.md>)；当前 SIM/FA 实验看[新加卷实验索引](</media/ltc/新加卷/autoeagle/eskf_data/experiments/README.md>)。历史日志中的旧绝对路径以归档搬迁映射为准，不恢复顶层别名。

## FA16：Loop44 + Map 1224 跨包诊断

原回放末端覆盖已核实；NDT 19.995 Hz、内部状态 99.524 Hz。修复预选圈与全部可用圈混用。预选三圈 G1 同历元 877 对，ESKF/NDT/生产 EKF 对 GPS1 的 XY RMSE 为 0.572/1.137/1.486 m，八圈敏感性为 0.913/1.283/1.987 m。ESKF 对 NDT 的纵向落后方向复现，幅值从 Loop32 −8.66 cm 增至 Loop44 预选 −65.72 cm，不等同于真实时间延迟。旧 run_17 轨迹损坏，Map 0105 不能同历元配对。不声明绝对精度或生产替换资格。见 [FA16 报告](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md#fa16-续接结果loop44--map-1224) 和外置 `experiments/fa16_loop44_1224/final_audit_v1/`。

## FA15：Loop32 + Map 1224 实车回放

运行记录位于外置 `experiments/fa15_loop32_map1224_2026-12-18/`，包括两次开发诊断 `manual_01`、`manual_02` 和正式回放 `manual_03`。通过现有 REPLAY 九宫格启动，ROS Domain 221，当前研究 ESKF 可执行文件来自提交 `452e5ec` 的研究 overlay。Map 1224 加载 55,645,991 点。Loop32 原包的前轴相对 base_link 为 1.606 m，实际 Bosch 杆臂为 −0.044/0.172/0.0403 m，GPS1 按本次指定的 3.247/0/0.583 m 处理。Wheel 关闭。

第一次手动发布初值进入历史重传播分支并因缺少速度种子被拒。重试使用相同包内位姿和原始 Header，在静止段对应的仿真时间发布，ESKF 原生初始化成功。原包 Kistler 状态码 1 持续至约 +36.2 s，状态变为 0 后 ESKF 激活并进入 TRACKING。首轮在进入赛道后发现包内 EKF/LIO 初值 Z≈−30.46 m，而 Map 1224 同一区域点云地面中位数约 −1.12 m，随后的匹配出现高残差和拒绝。按 FA14 记录的固定 +28.49 m 高程基准差转换初值的 Z，其余位姿及 Header 保持原样，另起回放仍观察到 Kistler 有效前约 31 s 的无速度观测传播使首批 Seed 偏离。正式回放从原包起点播放，以起步前 +36.3 s 的包内位姿及其原始 Header 初始化，复用同一固定 Z 转换。原生记录显示 pose age −0.7 ms、Kistler 速度种子 0.44 m/s、随后成功激活，首批 NDT 收敛。运行目录保留各终端启动命令、日志、三类内部状态和事件记录、完整 NDT 消息及逐帧 profiling。精度口径为赛道区间内 GPS1 原始历元、固定 −75 ms、共同 GPS 样本及 base_link；结果以回放结束后生成的 `gps_metrics.json` 和实际末端覆盖为准。

正式回放完成 842.702 s，最后状态 Header 距最后 bag record 1.63 ms。内部高频状态 80,473 条，录制的 NDT Match 16,122 条，LiDAR 事件 16,122 次全部接受，NDT 队列丢帧计数 0。NDT 逐帧匹配耗时 P50/P95/P99/max 为 2.12/3.67/5.51/11.22 ms。记录包括 frontier 更新前后状态，未保存完整 scan-time prior/posterior。原始 GPS1 可从未改动的输入包复算。

G0/G1 共同历元 2,718/2,684，覆盖 542.16/535.16 s，最长连续段 180.40/119.00 s。G0 下按指定 3.247 m 杆臂，ESKF/NDT/生产 EKF XY RMSE 为 1.399/1.486/1.141 m，横向 RMSE 为 0.092/0.100/0.345 m。采用包内前轴 TF 与 URDF 天线相对安装推得的 1.738 m 作为敏感性对照，同样本 XY RMSE 为 0.177/0.148/0.797 m，纵向均值由 +1.393/+1.479/+0.976 m 变为 −0.116/−0.030/−0.533 m。杆臂身份改变 XY 排名，正式精度须闭合 Loop32 GPS1 与地图的实际参考点。两口径下横向结果一致。GPS 评价范围内最高 15.29 m/s，25 m/s 高速弯组为空。≥10 m/s 且 |yaw rate|≥0.10 rad/s 的 58 个弯道点，横向 P95 为 0.111/0.131/0.743 m。

同源地图诊断支持继续受控工程影子试验。优先闭合 Loop32 车辆参考点，再用非建图数据验收。完整统计见 `manual_03/gps_metrics.json`、`gps_lever_sensitivity.json` 和 `course_motion_metrics.json`，配对残差保存在同名 CSV。本次没有独立原始建图轨迹的身份闭环，所以不报告地图轨迹精度。

## FA14：Loop44/Loop32 实车精度证据审计（2026-12-18）

FA14 复用 Loop44 run_17 的约 99.8 Hz ESKF `seed_trace`、18,278 个 LiDAR 事件以及原始 VectorNav GPS1；没有启动新回放。Loop44 GPS1 的高质量筛选子集为 4,217/4,589 点，但 Header 是接收时刻，fix=8 的厂商/项目语义及有效测量历元未独立标定。把当前 ESKF 内部 IMU 状态按配置杆臂转换到 GPS1 天线后，固定 0 ms 的 GNSS 相对 XY RMSE/P95 为 2.448/4.250 m；沿用历史、未经标定的 −75 ms 假设则为 0.583/1.030 m。历史生产 EKF 在相同 GPS 筛选口径下分别为 2.752/4.824 m 与 0.510/0.808 m，时间假设会翻转方案排序；这不是绝对精度排名。1/2/5/10 s 相对位移误差也对时移敏感，详细数值见 [FA14 报告增补](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md#fa14-实车地图溯源与定位精度证据-2026-12-18)。当前 ESKF 与 NDT 的 18,278 个同 Header base_link 位置分离 RMSE 为 0.721 m（P50/P95 0.423/1.406 m），只表示闭环内部差异；事件未保存完整 NDT 四元数，不能给 NDT 绝对位置/航向精度。

用户确认 Map 1224 来自 Loop32_fix_tf_sensors。现存 FAST-LIO 配置/launch 支持“已 deskew 点云 + IMU 的 FAST-LIO 建图、PGO 节点未启用”的解释，但没有原始生成运行的 commit、配置哈希及轨迹/地图哈希闭环，因此精确建图构建仍未证实。Map 0105 的来源也未闭合；其与 Map 1224 文件哈希不同，二者共享 XY 区域且约有 28.49 m 原生 Z datum 差，不证明直接派生关系。Loop32 的同源性排除了把其 LIO/建图轨迹当作独立留出精度证据；原始 GPS 仍可能是独立传感器参考，但必须先确认建图初始先验、地图到 ENU 的固定变换、GPS 测量历元及 fix=8 质量语义。Loop44 GPS/INS 派生参考、生产 EKF、NDT 和自身建图轨迹也都不是独立真值。结论：目前没有可申报的实车绝对 XY/Yaw 精度，NDT 绝对匹配精度未确认；研究 ESKF 可进入非生产工程影子运行，但不能据此替代生产 EKF。没有发现需要修改定位算法的独立证据，也没有开展新回放。

## FA13-C 最终状态：SIM-1 与 Loop44（2026-12-18）

SIM-1 Map-B run_08 完整播放并完成单次诊断：Match XY RMSE 9.87 cm，scan-time ESKF prior→posterior 9.43→9.08 cm，Yaw 0.0988→0.0927°；高速弯横向 P95 18.10 cm。延迟重传播缺陷和 IMU/Kistler 因果贡献仍未能隔离；Yaw 降 R 仅有单步冻结反事实，segment 242 有回退，三个后端改动均不晋级。

Loop44 run_17 以包内静止段 EKF 位姿初始化，当前研究 ESKF 原生接受并激活，完整 917.793 s 播放到 EOF；输入总计数全部匹配，402,584 条输出的 Header 平均频率 439.61 Hz。runner 的诊断状态轨迹为 5,814 行，低于现存 7,000 行门槛，因此 qualification 保留为 NOT_RUN，不能把话题输出吞吐当作 NDT 20 Hz 或精度结果。没有独立真值，不能报告绝对精度。受控非生产源影子工程验证已完成；精度资格及替代生产 EKF 尚未具备。详见 [FA13 最终报告](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md)，机器记录在 `experiments/fa13c_loop44_current_eskf_2026-12-17/run_02/full_replay_17/`。

## FA13-C: Loop44 当前研究 ESKF 运行链实测门（2026-12-17）

用户恢复实车测试后，确认的宿主机 Loop44 原始 bag 已通过全包静态审计：SHA256 `0be29d090557accc27581007b45660cb5b0063dbcbdd3f3b798e33ff64c1db14`、917.793 s、1,082,535 条选定事件。宿主机实验卷实际为 `rw`，写探测通过；canonical ESKF overlay 验证成功。外置 Map 0105 SHA256 为 `8561cd2254ed35164134a3146e89dfcd403643193ff11c84db93fde2b77ad52a`，`preflight_03` 的 `static_preflight` 为 PASS。

一次 live-stack 启动在 bag/player 前被 runner 终止。实际进程映射证实 `libndt_gpu_matcher.so` 合法地同时被 global_init 与 NDT container 加载；原唯一消费者检查有误，已在本地提交 `ae68459` 修正并通过 36 项 runner 合同测试。更早的真实硬失败是 global_init 启动日志显示实际地图为系统路径 `/home/ltc/flyagle/data/map_data/map_1224.pcd`，不符合外置 Map 0105 runtime contract。global_init 运行二进制早于当前含 `config_file` 参数的源码，导致外部 YAML 未生效。未播放 Loop44 bag、未取得输出率/延迟/鲁棒性或精度。未修改 auto-eagle、地图或 bag。

Loop44 当前研究 ESKF仍为 **NOT_RUN**，不是算法失败；旧 I5-Final 的 19.90 Hz 仅是生产栈历史工程数据。下一步需在仓库允许的唯一构建规则内取得支持外部 `config_file` 的研究 global_init，并证明运行时加载的确是外置 Map 0105，之后才能重走 live-stack 资格门和全包回放。最新记录见 [FA13 审计](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md) 与外置 `experiments/fa13c_loop44_current_eskf_2026-12-17/run_01/`。

## FA13-C continuation: complete SIM diagnostic and Loop44 inventory (2026-12-17)

The stale SIM Fusion/NDT paths and R3 runner config were repaired in an
external research overlay/config; no alias was created and no historical
artifact was overwritten. The full certified 391.475 s Map-B SIM-1 input was
played to EOF twice (`DIAGNOSTIC`): the first run missed 12 Kistler, 12
Kistler-status and 7 Wheel callbacks; a single 0.5x recovery run matched every
input count but its final state Header was 9.464 ms before the exact configured
end Header, so the strict runner status remains `NOT_RUN`. Offline trace
reanalysis found that the
previous new-run evaluator wrongly subtracted an IMU lever arm from NDT's
already-base_link position; fixed result is 9.90 cm XY and 5.96 cm lateral
Match RMSE. The event trace does not preserve enough orientation data for
current-run NDT yaw. Run 08 has 796 Map-B scan pairs: scan-time LiDAR prior /
posterior XY is 9.43/9.08 cm and Yaw 0.0988/0.0927°. The 100.01 Hz seed trace
has 37,676 rows. Primary/shadow same-order comparison had 320,514 comparisons
with zero state or event-identity mismatches. Frozen-prior Yaw-R one-step
counterfactuals are not full trajectory shadow arms; no parameter candidate
is promoted. Delayed replay ordering and isolated IMU/Kistler causality remain
untested. The raw Loop44 bag is present on the host at
`/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3` (70,760,001,536 bytes);
the user asked to pause after SIM-1, so no Loop44 preflight or replay was
started. Current research ESKF Loop44 validation and production replacement
remain NOT_RUN. See the continuation section of the
[FA13 audit](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md) and the
external capture at
`experiments/phase_fa13c_final_diagnostic_2026-12-17/runs/map_b_full_diag_08/`.

## FA13-C: 当前运行资格复核（2026-12-17）

Host-level external-volume check is `rw` and the bounded write probe passed.
The current ESKF overlay was built and verified through the canonical
`eskf-workspace build` entry. A migrated Map-B `DIAGNOSTIC` configuration now
pins the certified R3 input, maps, parameters, launch/QoS files and runtime
binary hashes. Its real `--preflight-only` result is `status: NOT_RUN` and
`static_preflight: NOT_RUN`, with the first hard failure identifying the
compiled-in SIM Fusion YAML path. The archived Fusion and R3 NDT libraries
still contain missing `/autoeagle/...` config paths, and R3's NDT YAML names a
system-disk Map-A copy. The canonical Map-A is byte-identical (642,591,493
bytes; SHA256 `7d34abe2…d6d054`); Map-B is pinned to SHA256
`07f39c4c…04f813c`. No replay or ROS stack was started. The ESKF-only build
entry does not rebuild Fusion/NDT; to preserve the no-other-build-command and
no-overwrite-history rules, their overlays were not altered. Consequently the
three backend contrasts and current research ESKF Loop44 run remain NOT_RUN;
legacy I5 evidence is not a current ESKF real-vehicle qualification. See the
[FA13 audit](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md) and the
external FA13-C qualification record at
`experiments/phase_fa13c_final_diagnostic_2026-12-17/`.

## FA13-B: backend decision and Loop44 evidence boundary (2026-12-17)

FA13-B reused the complete FA12-R3 Map-B archive and the existing I5-Final
Loop44 full-package telemetry. An initial sandbox `findmnt` view incorrectly
showed the external volume as read-only; a host-permission recheck confirmed
`rw`, and a temporary empty-file write probe passed and was removed. The ESKF
overlay built successfully with the mandated workspace. Replay still did not
start because the archived SIM binaries point to missing `/autoeagle/...`
compiled config paths, and the NDT base-map YAML names a system-disk copy
instead of the canonical data-root map. FA12-R3's DIAGNOSTIC_ONLY event trace
does not preserve request-level NDT seed identity, complete scan-time prior /
posterior, full frontier state revisions, or event H/P/S/K. Its native
shadow trace implementation can preserve those fields, but they were not
enabled in the archived run. Thus delayed-vs-time-sorted equivalence,
IMU/Kistler causal contribution, and the 1°/0.5°/0.2°/0.1° yaw-R sweep are
**NOT_RUN**, not inferred from the G/D budget.

The existing Loop44 I5-Final run completed 917.804 s with 18,263 NDT outputs
(19.90 Hz), 18,226 accepted / 37 rejected LiDAR updates, 275,129 IMU inputs,
zero IMU input/queue drops, NDT quality 837 Good / 53 Poor, and no LOST state.
IMU replay P95/max was 0.364/0.710 ms; queue wait P95/max 1.134/2.121 ms.
This is useful legacy real-time/continuity evidence, not validation of the
current research ESKF: it used the production I5 stack/configuration and has no
independent absolute trajectory truth. The archive records the static fusion
branch's +50 ms shift as a source-path issue, but does not establish that this
branch was used in I5-Final. See [FA13 report](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md)
and [Loop44 I5-Final report](/home/ltc/flyagle/data/rosbag/loop44/i5_final_cfg_917/REPORT.md).

Decision: do not promote an ESKF backend parameter or propagation change from
the current evidence. The only live-vehicle candidate is a research-only
shadow comparison after the experiment volume is writable and a qualified
current-ESKF real-input runtime contract exists. The immediate precision
priority remains distinguishing Map-B/NDT bend residuals from scan-time ESKF
response with one complete native diagnostic record; no production change is
authorized by these results.

## Phase FA13-A2: corrected Map-B time and error audit (2026-12-17)

FA13-A2 independently rechecks FA13-A against the archived FA12-R3 traces and
source. It corrects a sign interpretation: for `D = next_before² -
previous_after²`, positive is inter-event error growth. The 797 XY D terms sum
to +0.6191 m²; the 798 same-frontier LiDAR G terms sum to +0.6823 m² reduction.
The squared-error budget closes to 4.2e-17 m², with endpoint change -0.06320
m². The `38.23 cm` “Seed error” used Scan-time GT for an earlier causal Seed;
against its own Header GT, the same 798 Seeds have XY RMSE 9.81 cm, while GT
motion over their median 9.22 ms age is 34.17 cm median. NDT source selects the
nearest buffered EKF pose (either side of scan time), with no propagation or
interpolation; the archived run does not identify the actual selected message.

The archived 95.5 Hz seed trace stores the IMU-origin current internal state;
converted to base_link and evaluated on its own physical Headers, it has XY
RMSE 9.79 cm, lateral RMSE 6.89 cm and yaw RMSE 0.104°. It is not a logged
scan-time posterior nor proof of NDT seed consumption. Sparse-state-to-scan GT
chord interpolation has 2.16 cm XY and 1.89 cm lateral RMSE overall, 3.40 cm
lateral RMSE in high-speed bends (P95 6.00 cm). This is material to a reported
0.58 cm lateral RMSE difference, but is not a scalar correction to subtract.
After projecting both estimates into the same GT body frame, NDT/ESKF lateral
RMSE is 5.95/6.52 cm. Their paired XY vector decomposition closes exactly, but
the paired XY-vector delta has 10.47 cm RMSE and NDT-to-ESKF error component
correlations are 0.56/0.28; the per-event update history is not identified, so
similar RMSE is not source attribution. Segments 241/242 retain
about 10.5/9.6 cm signed lateral means in this closed-loop sample; 222/223 have
19.6/12.8 cm median absolute lateral error, but FA11 used different per-sample
scene coverage there. No replay or production parameter change was made.
Structured A2 results are in `/tmp/fa13-mapb-a2` because the external NTFS
volume is still read-only. See the [FA13 audit](adaptive_ndt_20261210/FA13_MAPB_RESIDUAL_AUDIT.md),
[recompute tool](../research/adaptive_ndt_20261210/fa13/audit_mapb_residuals.py),
[regression tests](../research/adaptive_ndt_20261210/fa13/tests/test_audit_mapb_residuals.py),
and [FA12-R3 archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r3_mapb_closed_loop_2026-12-17/REPORT.md>).

## Phase FA8: fixed-map cross-lap bias predictability (2026-12-16)

FA8 rechecks the full SIM-1 scan-header NDT archive and raw innovation identity, audits repeated-route statistics with physical-bin/lap weighting, random-location controls, and block bootstrap, and runs leave-one-lap prediction. A ground-truth-arc lookup predicts same-route error strongly, but remains a supervised route-bias upper bound; it neither identifies a map cause nor provides a deployable correction. Same-origin raw-map/0.8 m ROI plane comparisons have low valid surface coverage. Fitness and score are duplicate fields, and full-run direction curvature/correspondence support is unavailable, so no calibrated uncertainty or map candidate is promoted. The initial FA8 same-event Kistler `vy` ablation attempt failed replay startup qualification and remains excluded. The corrected runner's stationary 10 s arms are not bend evidence. See [FA8 report](adaptive_ndt_20261210/FA8_SPATIAL_BIAS_RESULTS.md), [runner repair](adaptive_ndt_20261210/FA8_REPLAY_RUNNER_REPAIR.md), [FA8 source](../research/adaptive_ndt_20261210/fa8/README.md), and [external archive](/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/REPORT.md).

### FA8-R dynamic motion continuation

The raw SIM-0 `/flyeagle/a2rl/vn/ins` message reports the `vectornav_ant1` antenna position and has a custom timestamp. Applying the recorded static TF and attitude produces same-Header base_link/GT agreement below 1 μm XY at initialization and the first NDT Scan Header; this is only an internal frame/time check because INS and GT may share simulator truth. The first NDT match is 0.376 m XY from GT and its first accepted LiDAR update moves the replay frontier 0.299 m planar. The old ROS-now state trace does not preserve exact scan-time posterior/K.

Four single-run 205 s M-C/M-D and M-C/M-E comparisons completed with fixed LiDAR on/off. M-D removes only Kistler `vy`; M-E removes Kistler and Wheel velocity updates. Neither shows stable lateral improvement with LiDAR on. Without LiDAR, both alternatives diverge, and M-E is unsuitable for long dynamic propagation. Since intervention modes were active from initialization, per-anchor horizons include prior divergence and do not isolate local 0.1–10 s motion response. Each condition is diagnostic only, with no independent replay repeatability claim. See [FA8-R results](adaptive_ndt_20261210/FA8R_RESULTS.md) and [FA8-R archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/fa8r_dynamic_2026-12-16/REPORT.md>).

## FA6-R: continuous geometry implementation audit (2026-12-15)

The direction proxy now uses the correspondences that actually win the G0/G1
objective. G3S now gates the point fallback on geometric support rather than
the residual winner. Neither fix establishes a new accuracy result; FA6
promotion is unchanged. See [audit and regression evidence](adaptive_ndt_20261210/FA6R_GEOMETRY_IMPLEMENTATION_AUDIT.md).

## Frontend Phase FA6 (2026-12-15)

FA6 independently rechecked FA5 G1's 60-step labels, geometric qualification,
window mapping, and G1/G2 numerical divergence. A constrained deterministic
grouping variant G1-B removes the prespecified remote-bridge false minimum in
synthetic double layers. The authorized 69-frame E1 diagnostic expansion did
not reproduce lateral gains across high-speed bends: straight/static windows
improved while several bend windows regressed. Same-map high-density geometry
increased component coverage but had mixed seven-sentinel pose effects. P0's
point-plane runner did not qualify as an optimizer comparison. T8-89, holdout,
damage sweeps, CUDA, and ESKF remain not run. See [FA6 report](adaptive_ndt_20261210/FA6_GEOMETRIC_FIELD_RESULTS.md),
[FA6 source](../research/adaptive_ndt_20261210/fa6/README.md), and [external archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/REPORT.md>).

## Frontend Phase FA5 (2026-12-14)

FA5 checked the six FA4 H2-D stall poses and found frozen/full dynamic gradient disagreement, including three opposing directions. A finite-support continuous squared-geometry proxy passed ideal-plane, double-layer and derivative synthetic checks, then ran G0/G1/G2/G3 against seven exact frozen E1/T8 inputs. No pre-registered arm passed the seven-frame mechanism gate: the Gaussian-guided arm had incomplete map support and mixed accuracy, while sparse point fallback lacked independent benefit. Two preselected same-map high-density ROI diagnostics improved geometry coverage but did not prove accuracy gain over native NDT. The exact implementation stops before E1/T8 full sequences, independent bends, CUDA and ESKF. See [FA5 generated report](adaptive_ndt_20261210/FA5_CONTINUOUS_GEOMETRY_RESULTS.md), [source](../research/adaptive_ndt_20261210/fa5/README.md), and [external evidence](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/REPORT.md>).

## Frontend Phase FA4 (2026-12-14)

FA4 independently rechecked the FA3 native-NDT-supported local surface
candidate. It found that the old H2 implementation's infinite Seed-support
guard invalidated its outer acceptance test: every one of seven native NDT and
same-Header GT endpoints was rejected despite a finite declared outlier cost.
Removing the guard allowed real objective decreases, but H2-B/C/D achieved
0/7 qualified convergence, so the method remains `INSUFFICIENT_EVIDENCE` and
full E1/T8/holdout/damage runs were correctly not started. The same-map raw
`yas_north_0911.pcd` density audit confirms the 0.8 m map downsample removes
substantial local detail, without yet proving pose-accuracy benefit. The FA3
space-block influence sign was confirmed; its correlation remains a local
sensitivity result, not calibrated covariance.

See [FA4 results](adaptive_ndt_20261210/FA4_NDT_SURFACE_QUALIFICATION.md) and
external archive
[`phase_fa4_ndt_surface_2026-12-14`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/REPORT.md>).

Last updated: 2026-12-17. This is the first-stop index for research in
`eskf_localizer`; read it before repeating a data audit, replay, or rejected
candidate. It points to reports and structured evidence rather than duplicating
their full conclusions. External-volume paths refer to the mounted research
archive and original bags remain read-only.

## Current research line

The active line is the **adaptive LiDAR matching / uncertainty method review**,
with production code and raw bags kept read-only. The 2026-12-10 audit and
falsifiable experiment design are in
[`adaptive_ndt_20261210/README.md`](adaptive_ndt_20261210/README.md).
It audits the actual local dirty working tree at `39f7d71`, reviews KISS-ICP,
FAR-LIO, LIO-EKF and MAD-ICP against pinned official sources, and maps prior
NDT/GICP/covariance evidence without repeating replays.

New read-only result: all 4,597 valid SIM-0 baseline OMP frames have fitness
0.0806457–1.0482 m², with zero frames above 4 or at/above 10. This archived
normal input offers no fitness-admission or adaptive-R decision difference
for the managed-fitness single-point check; a new fixed-observation A/B is
not warranted for that input alone. This does not complete general SIM-8B
normal-path regression. Source and recomputation are bound in
[`sim0_managed_opportunity.json`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/sim0_managed_opportunity.json).

No new matcher, quality state machine, R/P policy or replay was implemented.
The first proposed experiment is fixed-pose residual/support/influence
analysis with controlled point removal and KISS scale shadow evaluation.
Only evidence of useful association changes can justify an adaptive NDT
candidate. Local full rank, low NIS and Seed–Match agreement remain unable
to certify absolute-map correctness; the trusted-anchor NO-GO is inherited.

### Inherited SIM-8B closure

SIM-8B is in historical-evidence review. The trusted-anchor recovery candidate
is **NO-GO**: SIM-0 positive and stable wrong-absolute-branch cases both
abstained, while one Loop44 high-fitness admission has no independent absolute
truth. Do not resume parameter patching or full replay without a new
discriminating evidence source. Loop7 raw/derived zero statistics are already
audited; the current ESKF source comparison below answers the narrower
inheritance question without reopening the bag. SIM-8B's normal full-SIM-0
accuracy acceptance remains a separate uncompleted item.

## SIM lineage

| Phase | Research question and durable conclusion | NO-GO / rejected direction | Evidence and remaining work |
|---|---|---|---|
| SIM-1 | Establish Autoverse GT baseline; B group ESKF + NDT-OMP system-level gain. Baseline XY RMSE 0.321 m; XY P95 0.495 m; high-speed bend lateral P95 ~0.345 m; Yaw P95 ~0.294°. | Does not prove independent superiority of 15D state model; do not attribute whole-system gain to ESKF alone. | [`SIM1_RESULTS.md`](SIM1_RESULTS.md), [`SIM1_COORDINATE_CONTRACT.md`](SIM1_COORDINATE_CONTRACT.md); external `SIM-1/`. |
| SIM-2–4 | Frontend/system comparisons; CUDA-NDT retained as separate runtime result. SIM-4 rejected direct transfer of FAR roll/pitch reference; longitudinal +0.23 m offset cause unresolved and intentionally not a fusion blocker. | No further NDT/GICP/X-ICP comparison, seed perturbation, or roll/pitch transplant in SIM-5 onward. | [`SIM2_RESULTS.md`](SIM2_RESULTS.md), [`SIM3_RESULTS.md`](SIM3_RESULTS.md), [`SIM4_RESULTS.md`](SIM4_RESULTS.md). |
| SIM-5 / 5B | Kistler vx/vy are strong simulated observations; Wheel fallback and axis-R tests did not produce a stable overall gain. Current default low-speed arbitration is Kistler vx >=1 m/s, Wheel vx below 1 m/s or when Kistler is unusable; Kistler vy remains independently used. Reliability-first low-speed Kistler is optional, default off. Full closed-loop differences were sub-millimetre and not repeatably beneficial. | Do not report the historical low-speed Wheel issue as fixed by the optional flag; it has not been validated against that real failure. No production change to R, LiDAR yaw weight, arbitration, or kinematic pseudo-observation. | [`SIM5_RESULTS.md`](SIM5_RESULTS.md), [`SIM5B_RESULTS.md`](SIM5B_RESULTS.md); `src/manager/velocity_input_manager.cpp`, `src/eskf_node.cpp`; archives `SIM-5/`, `SIM-5B/`. |
| SIM-6A / 6B | Small persistent position errors can pass physical/NIS gates; 5 s LiDAR outage produced 2.619 m max XY error, with peak at recovery boundary; invalid/drop Kistler falls back to Wheel, but valid +3 m/s error can cause ~29.8 m divergence and lockout. | SIM-6B multiframe monitor Downweight/Isolate was not accepted as default; it does not reliably solve prediction-side failure or recovery. | [`SIM6A_RESULTS.md`](SIM6A_RESULTS.md), [`SIM6B_RESULTS.md`](SIM6B_RESULTS.md); archives `SIM-6A/`, `SIM-6B/`. |
| SIM-7 | Focused on continuous observation rejection, prediction drift, and recovery; preserve fixed-observation versus actual NDT Seed feedback distinction. | A quality-rejection injection is a mechanism simulation, not a reproduction of `map_1013`; do not claim the production failure is solved from fixed-Match evidence. | [`SIM7_RESULTS.md`](SIM7_RESULTS.md); external `SIM-7/`. |
| SIM-8 | C1 can suppress some faulty velocity/match cases but misses acceptance/delay criteria; C2 never entered recovery in closed-loop runs. Loop7 review established that `twist_from_ins`/compatibility outputs are not raw ESKF inputs. | C1/C2 are not an overall validated solution; SIM-8 review explicitly rejected calling a synthetic optical-zero injection a real Loop7 reproduction. | [`SIM8_DESIGN.md`](SIM8_DESIGN.md), [`SIM8_REVIEW.md`](SIM8_REVIEW.md), [`SIM8_RESULTS.md`](SIM8_RESULTS.md); `SIM-8/scores/sim8_design_validation.md`. |
| SIM-8B | Oracle tests show base-R normal re-admission handles short rejection; recovery after an imposed 0.5 m steady posterior offset is slower (~4.2–4.5 s). Anchor positive and stable wrong-branch cases both abstain; one Loop44 high-fitness frame reaches admission but absolute correctness is unproven. | **Trusted-anchor candidate NO-GO**; no threshold loosening to force triggers. Do not add C2/P inflation/R scaling without a newly demonstrated need. | [`SIM8B_DESIGN.md`](SIM8B_DESIGN.md), [`SIM8B_REVIEW.md`](SIM8B_REVIEW.md), [`SIM8B_RESULTS.md`](SIM8B_RESULTS.md); archive `SIM-8B/`. |

## Loop7 background and current ESKF inheritance: reuse this record

Do not re-read or replay Loop7 merely to repeat the zero-value audit. Two
independent historical artifacts already cover the raw/derived distinction:

1. **Phase M M0 official-reader extraction** (T7, Header 1791985807.737–
   1791986057.723 s; 850–1100 s of the selected bag interval):
   [`M0_COMPATIBILITY.md`](/home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_m_native_feedback_20261027/M0_COMPATIBILITY.md)
   and structured
   [`M0_input_audit.json`](/home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_m_native_feedback_20261027/stats/M0_input_audit.json).
   It found 62,497 raw `/vehicle/eav26_bsu/wheels_speed` samples, with all-four-
   wheel zero rows occurring during the parked portions and nonzero median / max
   rates (25.775–28.025 / up to 67.575 rad/s). In the same 250 s interval,
   recorded `/localization/wheel_velocity` was exactly zero in all 24,114
   messages. `/localization/twist_estimator/twist_from_ins` had 23,735 messages;
   its all-components-zero count was only four. The bag had no EAV26
   `psa_status` topic. Phase M explicitly marked the correctly parsed EAV26
   converter path as **NOT_VERIFIED**.
2. **SIM-8 moving-zero episode analysis**:
   [`sim8_design_validation.md`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/scores/sim8_design_validation.md)
   (derived compact tables: `SIM-8/scores/sim8_design_validation.json`). During
   a 19.177 s window beginning Header 1791985910.361 s, the recorded
   `twist_from_ins` linear velocity was zero for 1,919 samples while raw
   Kistler mean vx was 1.057 m/s (min 0.220, max 6.540), raw wheel-derived
   speed mean was 1.075 m/s (min 0.686, max 6.514), and NDT path length was
   72.96 m. Recorded `/localization/wheel_velocity` remained zero. Kistler
   status `stst=0` is a motion-state flag, not proof of source health.

**Historical context carried forward:** at Loop7 recording time, the EAV26
Wheel protocol/producer chain was not yet valid for the intended use; the car
was operating on Kistler. The later braking issue concerned low-speed source
selection: while the car still moved, the old converter/EKF path could select a
zero Wheel-derived speed and the reported position then stopped progressing.
Treat this as the historical failure description, not proof that the recorded
`/localization/wheel_velocity` zero was the exact accepted sample in that
braking event.

**Current ESKF source check (no bag read):** `VelocityInputManager` still
contains the default 1 m/s arbitration: with valid Kistler `vx >= 1`, Kistler
`vx` is submitted and a nearby Wheel sample is suppressed; below 1, Kistler
`vy` is retained but `vx` is deferred in favor of Wheel when Wheel is
available. The optional `kistler.reliability_first_low_speed` changes this
priority so checked Kistler `vx` remains selected below 1 m/s, but
`src/eskf_node.cpp` declares it **false by default**. Thus the historical
low-speed zero-Wheel condition remains **possible in default ESKF** if a finite
zero WheelSpeed passes the adapter and Kistler is below 1 m/s. The raw EAV26
adapter marks finite converted values valid; Wheel's observation gate rejects
near-zero Wheel only when predicted speed exceeds 2 m/s, and otherwise allows
residuals up to 5 m/s. This leaves a low-speed braking band where a zero Wheel
sample can be fused while motion continues.

The current ESKF does **not** have an automatic rule that freezes XY pose when
selected speed is zero. It continues IMU propagation and normal LiDAR updates;
stationary evidence is used for explicit reset/global-init service paths, not a
general stop-state output freeze. A bad zero Wheel update can pull estimated
velocity toward zero and slow predicted motion, but source inspection alone
does not prove that it recreates the historical position freeze. With the
optional reliability-first parameter enabled and valid Kistler, that specific
low-speed switch is avoided; if Kistler is invalid/stale, Wheel remains the
fallback.

**Conclusion:** current default behavior does not guarantee avoidance of the
historical low-speed Wheel failure. It retains the 1 m/s rule and treats finite
zero Wheel speed as a potentially valid observation subject to physical gates.
However, there is no direct evidence that current ESKF reproduces the old EKF's
exact position freeze, and explicit freeze logic is absent from the inspected
path. This is a source-level risk finding, not a request to turn on a rigid
low-speed Kistler rule or reopen Loop7. SIM-5B found no stable overall gain for
reliability-first arbitration; do not change the default outside a focused,
precision-led comparison.

### Related historical reports

| Artifact | What it confirms | What it does not confirm |
|---|---|---|
| [Phase M conclusion](/home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_m_native_feedback_20261027/PHASE_M_CONCLUSION.md) and [M1 root cause](/home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_m_native_feedback_20261027/M1_FEEDBACK_ROOT_CAUSE.md) | Native covariance/callback changes can alter Kalman gain, state, Seed, and NDT optimization path in controlled Loop44 replay; no independent absolute truth and no production-candidate validation. | Loop7 converter acceptance or map-absolute correctness. |
| [I7-H velocity-chain audit](../research/i6_9c_loop10/i7h/I7H_METRICS_AND_VELOCITY_AUDIT.md) | Original EKF consumes Converter vx/wz; ESKF ingests raw Kistler/Wheel at source Headers; current compatibility velocity is not posterior velocity. | A Loop7-specific acceptance record. |
| [I9-A startup failure](/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9_startup_refactor_2026-12-04/report/01_startup_failure_root_cause.md) | Separate Loop8 failure: valid Kistler was rejected against zero initialization and a Kistler adapter-availability check suppressed otherwise valid EAV26 Wheel fallback. | Same root cause as Loop7's recorded derived-zero episode. |
| [SIM-8 review N-3](SIM8_REVIEW.md#n-3-e6-把实车-loop7-的输出异常当成输入故障验证对象不成立) | Explicitly rejects treating `twist_from_ins` output zero as a raw Kistler input fault; ESKF subscribes to raw Kistler and EAV26 Wheel. | Root cause of the upstream output zero. |

No new Loop7 work is currently justified. The source comparison is enough to
answer inheritance risk without deciding whether the historical zero sample
was accepted. Reconsider only if a narrowly scoped test would change an
engineering decision on the active X/Y precision objective; a full bag replay
is not justified.

## I10 / I7 foundations and rejected candidates

| Line | Durable result / decision | Evidence |
|---|---|---|
| I10-P1–P5 / i10p3 | Real-car ESKF, registration comparisons, and failure analyses; high-level system gains must not be attributed to the 15D model alone. SIM-4 carries forward the unresolved longitudinal offset and the rejection of direct FAR Roll/Pitch transfer. | [`docs/i10p3/`](i10p3/), [`I10P4_RESULTS.md`](I10P4_RESULTS.md), [`I10P5_RESULTS.md`](I10P5_RESULTS.md), external `phase_i10p3_state_information_2026-12-05/`. |
| I7-C–H | Smoothing and vehicle-model fragments are not production-ready; I7-H corrected the replay metric selection and identified interface semantics. FAR-LIO is a distinct estimator framework, not a drop-in single-update replacement. | `research/i6_9c_loop10/i7h/I7H_METRICS_AND_VELOCITY_AUDIT.md`; external `phase_i7c`–`phase_i7i`. |
| I8–I9 | Real-data timing, sensor-chain, and startup checks expose interface/runtime hazards; keep raw input, recorded derived outputs, host clock, bag storage time and Header time distinct. | external `phase_i8b2a_velocity_time_decomposition_2026-12-02/`, `phase_i8p3_2026-12-04/`, `phase_i9_startup_refactor_2026-12-04/`. |

## Open questions worth carrying forward

1. SIM-8B's normal full-SIM-0 X/Y/Yaw comparison was not completed; this is an
   accuracy acceptance gap, separate from the NO-GO anchor candidate.
2. Default ESKF retains a low-speed Wheel-fusion risk by source inspection; no
   evidence shows it causes the historical position freeze. Pursue only if a
   focused, precision-led test can discriminate actual X/Y impact.
3. Phase M's EAV26 input parsing, steering semantics (PSA topic absent in the
   Loop7/8 inventory), and normal correct-input end-to-end converter path stay
   NOT_VERIFIED.
4. Loop44/map_1013 early high-fitness match absolute correctness has no
   independent GT; avoid stating that SIM-8B solves that real-car recovery
   failure.

## Adaptive matching audit (2026-12-10)

| Durable finding | Status and next discriminating evidence | Evidence |
|---|---|---|
| Current default ESKF is legacy fixed-R; managed fitness, subspace and SIM-8 are opt-in. Research selector rewrites internal CPU backend to `ndt_omp`. CPU OMP has its MT search loop disabled by default; GLL YAML/log text does not prove CPU line search. | Source-confirmed; record actual runtime build/config identity before any next experiment. | [Data chain](adaptive_ndt_20261210/01_BASELINE_DATA_CHAIN.md), [source locations](adaptive_ndt_20261210/07_SOURCE_LOCATIONS.md). |
| FAR native pipeline includes adaptive threshold; I10 G2 direct registration uses fixed correspondence/kernel values. KISS cumulative RMS has no forgetting; LIO-EKF implementation differs from paper threshold constants; MAD structural matching is not exact NN. | Method/source review, not demonstrated A2RL mechanism gains. | [Methods](adaptive_ndt_20261210/03_REFERENCE_METHODS.md), [inheritance matrix](adaptive_ndt_20261210/02_EVIDENCE_INHERITANCE.md). |
| Point count alone does not force PCL mean squared NN fitness upward; composition, overlap, target support, residual tails and pose change must be isolated. | Controlled fixed-input E0 proposed, not run. GT SIM-0 lacks indexed exact scan/ROI snapshots; nine existing I10-P5/S1 tuples were verified present and hashed. | [Fitness audit](adaptive_ndt_20261210/04_FITNESS_INFORMATION.md), external `phase_adaptive_ndt_2026-12-10/fixed_inputs_inventory.json`. |
| Bounded association support accounting for Gaussian extent is a conditional candidate; causal prediction-to-point uncertainty and precomputed raw geometry are secondary routes. | No default GO. No adaptive fitness threshold, trace(P)-fitness mapping, anchor reactivation, or H-inverse-as-calibrated-R. | [Routes](adaptive_ndt_20261210/05_CANDIDATE_ROUTES.md), [experiments and stopping rules](adaptive_ndt_20261210/06_FALSIFIABLE_EXPERIMENTS.md). |

All large references and evidence are under
`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/`.
Reusable read-only CSV summary code is in
`research/adaptive_ndt_20261210/summarize_existing_profile.py`.

## Adaptive-NDT E0 / E1a 实测（2026-12-10）

| 结果 | 决策与最小下一证据 | 路径 |
|---|---|---|
| 六帧真实 ESKF Seed/冻结 Scan/ROI 的 OMP probe 通过计数和原生 score/fitness 资格；历史未留预处理后逐点哈希；正常控制帧空间删点可使固定 T 的 F 双向变化，左右/Yaw 曲率贡献不均。地图前右块移除 2212 点使 F .185→6.029，而 NDT score 仅降 7.8%、pair 降 7.4%。 | 实车无 GT；仅成立机制证据。正常高速弯精度改进先补同 Header GT + 精确预处理 source/ROI/Seed 的短窗。 | [E0/E1a 实测报告](adaptive_ndt_20261210/08_E0_E1A_RESULTS.md)、外置 `phase_adaptive_ndt_e0_e1a_2026-12-10/e0_verification.json`。 |
| KISS 原式 4597 条正常 profile shadow 和同偏/纠偏 Oracle 显示累计尺度污染；保守 Gaussian 球门 τ=6/2.337m 在六帧 A0 完整迭代路径均零动作；τ=.9m 只删极低 score 权重的少数 pair。A0 双运行完全一致。 | **NO-GO：当前这项保守硬门的三个尺度不作为 E1a 精度候选**；不等于否定自适应搜索/连续权重。不得以零动作候选宣称精度收益，也不重开 anchor/managed fitness。 | [A shadow](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/a_shadow.json>)、[A0 路径](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/e1a_a0_repeat.csv>)。 |
| B 点空间 Jacobian 合成有限差分最大 1.92e-8，历史 P 离线 shadow 显示距离/姿态交叉项作用；C 正常方向贡献不均，但原始地图局部 PCA 与 GT 配对尚缺。 | B 数学 **GO** / 在线因果 prior **证据不足**；C 独立保留。下一步只采同帧首次消费 Pprior 与正常 GT 短窗，不修改 ESKF 更新/R/P。 | [B shadow](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/b_archived_p_shadow.json>)、[E0/E1a 实测报告](adaptive_ndt_20261210/08_E0_E1A_RESULTS.md)。 |

## Adaptive-NDT E1 同帧 GT 与 C-only 配准（2026-12-10）

一次隔离 SIM-0 回放捕获七个预选正常短窗的 69 个 source/ROI/Seed/GT 固定输入；同次 MCAP 恢复首版索引的完整精度 Seed，C0 两次终点完全相同。原始地图与降采样 Gaussian 配对的 12,019 个体素显示宽度主要混合了原始结构、体素分组和欠采样；1% 特征值下限不能单独解释 E0 实车约 .45 的宽度。可靠竖直薄平面通常已薄，宽/混合体素的法向不可靠。实车与仿真未完成同类结构严格同口径配对，迁移性未验证。

预登记 C1 只对几何可靠且当前宽的 0–12 个 Gaussian/窗将法向方差乘 .5，更新逆矩阵后实际 NDT-OMP align。69/69 帧收敛，59 个实际触发帧 **0 个≥5 cm 横向改善、0 个显著恶化**；两个高速窗终点零变化。**NO-GO：此选择器与 ×.5 变薄机制，不进入 E1b**；不能由此停止其他 C 几何/采样/关联研究。GT 的共同纵向偏差与原生精度上界未消除，不宣称厘米级绝对精度。

B 的实际首次消费 Seed/P 69/69 唯一配对，但 37 个 Seed 状态 Header 晚于 scan Header；3σ 点空间传播可在七个控制帧中为部分 DIRECT7 无支持源点增加候选，尚未证明对应正确。**B 数学及同状态 P 获取 GO；严格 scan-time 在线因果契约与 B-only 配准精度证据不足。** 下一项最小证据是同帧新增候选的身份/残差/方向贡献和严格事件截止，之后才单变量 B-only align；不重开硬球门 τ、anchor、fitness 门或 ESKF R/P。

完整方法、资格与数值：[E1 结果](adaptive_ndt_20261210/09_E1_GEOMETRY_AND_PRIOR_RESULTS.md)；外置证据根目录 `phase_adaptive_ndt_e1_2026-12-10/`。生产源码、默认配置和原始 bag 未改。

## Adaptive-NDT E1-R：关联与正常弯道误差定位（2026-12-10）

在原 69 帧冻结输入上完成实际 DIRECT26/DIRECT27 单变量 align，未重新回放。源码证实原生 DIRECT26 **不含中心格**，不是 DIRECT7 扩大；研究 overlay DIRECT27 是真正超集，A0 在原库/overlay 的 score、终点、迭代、pair 完全一致。DIRECT27 中位新增 15,087 pair 和 14.6% 指数权重、有效 source 覆盖 +170，但横向≥5 cm 改善/恶化为 **0/2 帧**，中位耗时 9.79→12.40 ms、P99 18.13→23.58 ms。原生 DIRECT26 为 6/26 帧改善/恶化，中位 59.82 ms。**NO-GO：无选择 DIRECT27 扩邻域和原生 DIRECT26 替换**；存在遗漏关联，却没有正常精度收益，不通过继续扫半径制造收益。

同 Header atomic LiDAR 更新的 raw innovation 重建 scan-time prior 位置：85.8/118.6/197.7 s 高速窗 Match 横向误差中位约 14.2/10.6/9.4 cm，prior 约 4.0/1.6/1.9 cm；49 s 窗则 Match 更好。69/69 接受，R 位置 .25 m²，X/Y 增益中位约 .063/.047，Header 位置修正中位 8.13 mm；多个弯道的前端 Match 偏差被现有融合小增益抑制，不能为前端候选改 R/P。DelayedReplay 事件 before/after 是 frontier 同时刻，不是 scan-time prior/posterior；完整 posterior 位置仍缺姿态杆臂修正。下一帧 Seed 按自身 Header 比较，不把跨时刻位姿差当因果修正。

Source CDR 审计表明 .8 m voxel 数与未封顶 source 点数一致；69 帧仅 10 帧触发 5000 点随机封顶，**两个约 36 m/s 和一个约 50 m/s 高速弯窗未触发**。VoxelGrid 大幅压缩密集回波，但尚未证明丢掉有益独立约束，C3 采样候选证据不足。B2 的实际消费同状态 P 可取，37 帧状态 Header 晚于 scan；atomic Header prior P 在 Match 后才产生，不能倒灌在线关联。低 fitness .094–.138 m² 对应 .003–.482 m 横向误差；局部 score/pair/覆盖/NIS 不能直接判绝对正确。

[E1-R 报告](adaptive_ndt_20261210/10_E1R_ASSOCIATION_AND_TRANSFER.md)和外置 `phase_adaptive_ndt_e1_2026-12-10/analysis/e1r_*.json`、`e1r_b1_27_*.csv` 为结果入口。下一项最小证据是已冻结高速弯窗 Seed→Match 迭代中原有/新增关联的方向梯度、地图/参考点偏差和源体素代表性分解；只在出现可预定义、线上不使用 GT 的选择性机制时再做单变量候选。没有进入 E1b/E2/E3。


## 新型配准与融合方法探索：实测更新（2026-12-11）

方法论文及官方实现复核见 [11 新方法审查](adaptive_ndt_20261210/11_NEW_METHODS_REVIEW.md)，15D 右扰动点级残差、信息计数与 DelayedReplay 时间契约见 [13 设计与连续场结果](adaptive_ndt_20261210/13_NEW_METHOD_FUSION_DESIGN.md)，本轮实测见 [12 固定输入实验](adaptive_ndt_20261210/12_NEW_METHODS_EXPERIMENTS.md)。

FastVGICP CPU 在 E1 同一 69 帧 source/ROI/Seed 上与 NDT C0/同 Header GT 配对：横向绝对误差中位改善 2.53 cm，但跨窗差异大，≥5 cm 横向改善/恶化 11/1；yaw 绝对误差中位恶化 0.0136°；53/69 达到库停止、16/69 未达到；frontend P50/P95/max=26.0/113.0/138.7 ms。**方法级参考 GO，当前原生配置不晋级**，不得作为已标定独立观测进入 ESKF。NM1 连续多平面场的具体固定实现继续 NO-GO 晋级（收益集中单窗、约 69 ms align P50），不泛化否定其他连续地图。

经融合话题修正后 SIM-0 T8 附近 89 帧连续捕获有效、零丢帧、89/89 NDT valid/converged，Seed/Match/Source/ROI 与同 Header GT 配对；NDT 横向误差从时间段A/B/C中位 9.91/6.53/5.32 cm，Seed 为 10.34/21.61/7.21 cm。三个时间段尚未独立几何标注为入弯/弯心/出弯；共同纵向参考偏差仍影响 XY。首轮融合节点订阅错误 topic 的空采集归类 `ENGINEERING_INVALID`。T8 还未跑 FastVGICP/NM1 同输入 align。

frame 1165 的八种预登记扰动（完整、随机删半、左右半空间删点、前向30°缺块、Seed 左移0.25m+Yaw1°、相邻ROI、地图x错位2m）仅为单帧机制哨兵：NDT 均达到停止条件；VGICP在随机删点时XY误差扩大至37.2 cm，前向遮挡及地图错位触及64次停止上限。不能据此作跨场景鲁棒性排序。证据与逐帧JSON位于外置 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/`。可复用 [T8 GT配对工具](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e2_t8_gt_eval.py>)。

**当前决策：无候选具备 E1b 连续精度验收或 E2/E3 融合/闭环准入。** 下一项最小工作是对 T8 的同一冻结输入做 VGICP 固定配准对照，并针对 FastVGICP 的 yaw/长尾/未收敛问题检查其 covariance 与重线性化数值路径；若不能在计算预算内跨独立高速弯改善横向误差，则停止当前原生配置。E1 七个旧窗口仍有消费 Seed 晚于 scan 的时间问题；新采集的 T8 89/89 Seed Header 早于 scan，完整15×15 P 与消费 Seed 状态 Header 在序列化误差内匹配，故现在可在 T8 上开展基于前端消费时刻因果 P 的离线 B-only 关联候选；Seed Header 到 scan Header 仍差 0.004–0.830 ms，严格 scan-time prior 需显式传播。尚无该候选精度结果，也不改后端 R/P。

## Adaptive-NDT B2：T8 因果先验辅助关联（2026-12-11）

T8 有效 retry1 的 89/89 消费 Seed 状态 Header 早于 scan Header **3.840–830.208 µs**，完整对称 PSD 15×15 P 与 Seed 状态唯一配对，P 在 Seed 接收前 **8.860–56.755 µs** 已发布。它是前端消费时可用的同状态因果 P，尚不是经 IMU/过程噪声传播的精确 scan-time prior。研究 overlay 用右扰动点 Jacobian `J=[I,0,−R[q−l]×,0,0]` 的 `3√diag(J P Jᵀ)`，在保留原生 DIRECT7 的同时选择 20 个边/角格中的部分；这与无选择的 DIRECT27 不同，更不是不含中心格的原生 DIRECT26。共享 P 仅控制搜索，未当作逐点独立噪声或后端 R。

89 帧原生有效 Gaussian 审计增加 **146,552 pair（+36.2%）**，恢复 **5,112** 个原 DIRECT7 无支持 source 点。冻结输入 A0/B2 各 89/89 收敛，同 Header GT 配对横向改善中位 **+5.12 mm**，5 cm 横向改善/恶化 **0/0 帧**；XY 配对改善中位 **−3.34 mm**。B2 前端准备＋align P50/P95 **3.655/12.117 ms**，A0 align **2.330/10.647 ms**，均排除 PCD 读取及地图重建，不能作为整机 20 Hz 签核。GT 事后占据代理仅 2,665/5,112 个新覆盖点在 GT 位姿获得 DIRECT7 支持。三个连续时间分段只是一处 T8 弯，不是独立场景。**本具体 3σ 轴向扩圈候选 NO-GO 晋级**；不事后扫 P 倍数、改生产 NDT/ESKF R/P 或以支持增量宣称精度收益。可进一步独立研究连续场、结构概率模型和同一 LiDAR 几何的固定更新表达；后者须先满足共享先验和单次计数契约。

[B2 完整方法与逐帧结果](adaptive_ndt_20261210/14_B2_T8_CAUSAL_SUPPORT.md)；外置归档 `phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_align.csv`、`b2_t8_gt_compare.json`、`b2_t8_gt_support.json`。上段“尚无该候选精度结果”记录的是本次 B2 运行前状态，现由本节取代。

### T8 单帧实际 LiDAR 因子的固定更新等价（2026-12-11）

T8 retry1 的 `output/output_0.mcap` 在 `/localization/eskf/lidar_observation` **确有**配准后、scan Header 更新前完整 15×15 P、6×15 H、6D innovation、完整 6×6 R/S 和 15×6 K；早前仅查 `events.csv` 得出的“无 scan-prior P”判断在此修正。frame 1055 的 scan Header `1796629251670411008 ns`、observation ID 1055、event ID 26196 唯一配对，实际接受一次。固定同一现有 6D NDT pose 因子及原有 R（位置 `.25 m²`、姿态 `1°²`），pose Joseph、信息形式和可逆相关 6D residual 形式的 15D 修正与右扰动 reset 后 P 差均 `≤5×10⁻¹⁷`；离线 K/S/δp 对记录差分别 `2.22×10⁻¹⁶/0/3.47×10⁻¹⁸`。重建 base GT prior→post 横向 `0.21429→0.20488 m`、XY `0.47070→0.46715 m`，仅为这一帧**已有更新**。无扫描时刻记录的完整后验 P 可直接逐元素核对；`events.csv` before/after 是 frontier，不能当 Header 后验。MCAP diagnostic 是 Match 后导出，**不能倒灌 B2 前端**；消费 Seed/P 早于 scan 但与诊断 prior base/P 分别相差 1.781 cm / Frobenius .005961，尚无 Seed→scan 严格传播契约。真正 NDT 点级 likelihood 的相关噪声、PSD 信息和关联身份仍缺，三路径等价**不构成新融合收益、独立点残差比较或 R/P 修改依据**。见 [15 实际单帧更新](adaptive_ndt_20261210/15_T8_SINGLE_UPDATE_EQUIVALENCE.md)、[研究脚本](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/fusion_single_frame_update.py>) 与外置 `analysis/fusion_single_frame_1055.json`。

### T8 UDF point-set screen and continuous A0 masks (2026-12-11)

三帧正常 T8 冻结输入通过 unsigned nearest-ROI-point lattice 的合成平面/角点梯度资格检查，并实际收敛；A0−UDF 横向绝对误差改善 +2.83/+5.86/+0.63 cm，但 XY 一帧回退，场构建 5.91–12.35 s/帧，故限于三帧方法筛选，明确不是 signed TDF，也没有 UDF 缺失点结果。NDT A0 在同一连续 89 个 T8 Header 上完成随机半数、左右半空间、前向 ±30° 缺块、组合缺块+Seed 偏移对照，各条件 89/89 收敛；配对横向中位改变量在 −0.08 至 −1.95 cm，单一弯道证据，不宣称跨场景鲁棒。原生 FastVGICP 的同点数 source covariance 单变量消融仍缺：现有 69 帧运行始终启用 PLANE covariance。详见 [12 固定输入实验](adaptive_ndt_20261210/12_NEW_METHODS_EXPERIMENTS.md)、[14 B2/T8 复核](adaptive_ndt_20261210/14_B2_T8_CAUSAL_SUPPORT.md) 与外置 manifest `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_t8_udf_u1_2026-12-11/t8_udf_mask_experiment_manifest.json`。


### 2026-12-11 bounded follow-ups: source covariance and UDF masks

FastVGICP source covariance was compared on three exact E1 frozen frames after raw CDR → finite/crop/0.8 m centroid one-to-one qualification. Native centroid KNN20 PLANE covariance vs raw cropped moments within the same centroid-specific physical K20 radius held all registration inputs and target covariance fixed; raw arm converged 2/3 and cost more after including KDTree/covariance prep. This is exploratory only, not a robustness result. Report and structured evidence: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_cov_source_2026-12-11/REPORT.md`.

T8 UDF point-set field mask screen reused a single per-frame in-memory field across normal, exact-manifest random50, and forward azimuth-gap sources for three sentinels. Build remained 5.88–11.85 s/frame; random50 converged 2/3, other conditions 3/3; per-frame GT changes were mixed. This remains one-bend sensitivity evidence, not cross-scene robustness. Details: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_t8_udf_u1_2026-12-11/udf/t8_udf_mask_screen.json`.

### 2026-12-11 NDT/UDF 缓存、失配反事实与几何因子

复用 T8 同一 89 帧冻结输入，完成 0.5 m unsigned point-set distance lattice 离线缓存和全窗配准。23 个局部地图 hash 共 137.7M voxels / 550.7 MB，构建 258.6 s；正常 UDF 成功 70/89，成功子集横向中位 4.17 cm、XY 33.63 cm、Yaw 0.0210°，align P95 38.9 ms。NDT 为 89/89、横向 8.10 cm、XY 39.77 cm、Yaw 0.0381°、P95 10.69 ms；FastVGICP 68/89、横向 5.95 cm、XY 38.95 cm、Yaw 0.0463°、P95 74.0 ms。UDF 高速弯成功子集相对 NDT 配对中位横向改善 3.29 cm，随机删点 5/10/20% 下配对改善 2.14–2.91 cm；仅一处 T8 弯窗，**支持独立弯 E1b，不支持生产准入或稳定 P95 结论**。缓存域仍绑定冻结 Seed 局部覆盖。

缓存 UDF 的 NU1 NDT-terminal warm-start 与 UDF direct-Seed 三哨兵终点差 4.2/20.0/38.9 mm、误差方向混合，当前具体实现 **NO-GO**。固定世界面板反事实覆盖额外结构、几何遮挡和组合，NDT 三条件均 89/89 收敛，故不能声称该面板模拟证实 NDT 会失效。frame1055 UDF 几何因子一次离线更新虽改善横向，但纵向/Yaw 恶化；分块独立 R 未标定，当前融合模型 **NO-GO**，仅证明 15D 右扰动几何因子可实现。详见 [16 NDT/UDF 缓存及几何融合实测](adaptive_ndt_20261210/16_NDT_UDF_CACHE_MIXTURE_AND_GEOMETRIC_UPDATE.md)。

## Phase NM3 continuous probability field (2026-12-11; superseded by 2026-12-12 supplement)

PF1b remains NO-GO (5/16 effective convergence; median lateral gain 0.33 cm; XY median regression 1.89 cm; second-scale runtime). Its center-anchored Wendland weighting additionally shifts the score extremum for eccentric Gaussians (0.42 m mean offset produced 0.299 m extremum displacement from the mean). PF2 local 27-cell truncation underestimates density by 27.47% at one specified query; this is not global integrated probability mass loss. PF2 sentinel align reached a +2 m translation bound and was rejected. PF3 exact full-mixture align ran 16 frames but showed no independent-window precision gain and seconds-scale CPU runtime; this implementation is stopped. For geometry-level ESKF, F1 was subsequently executed on 79 offline frames; the tested calibration and MAP candidates did not improve held-out position accuracy and do not enter closed loop. Details are in the [NM3 supplement](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/NM3_SUPPLEMENT_20261212.md>) and [F0/F1 calibrated evaluation](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/fusion/F0_F1_geometry_calibrated_eval.json>).

## Phase NM3 有限补充与几何级 ESKF 实测（2026-12-12）

继承 commit `cd3d656`；不重跑原始 bag。PF1b 维持 NO-GO，补充证明其 Wendland 权重锚定体素几何中心会使偏心 Gaussian 的 score 极值偏移：均值离中心 0.42 m 时极值距中心 0.1214 m、距均值偏移 0.2986 m。PF2 的 27-cell 截断仅在指定查询点相对完整 mixture 密度低估 27.47%，不是全空间积分质量损失。PF2/PF3 完整梯度通过有限差分；PF2 sentinel 错误触及 +2 m 边界而停止。PF3 精确全图 mixture 完成 16 帧：横向绝对误差改善中位 1.05 cm，但仅一帧达 5 cm且无独立窗复现；运行中位/P95/max 14.44/71.78/78.45 s，故该 CPU 实现停止，不泛化否定连续概率场。

几何级 F0/F1 已从归档审查推进到 79 帧实际离线更新。E1 69/69、T8 89/89 scan-Header prior/P 精确 join；E1 中 37 帧 Seed Header 晚于 Scan，因此这些 prior 只作为配准后的离线后端证据，不是前端因果 prior。使用 E1 窗0/2/4共30帧训练、窗1/3/5/6共39帧隔离验证，另以 T8 10帧作 holdout。重建 DIRECT7 关联共 1,531,253 pairs；这是按冻结输入新生成的关联，不是历史逐回波关联日志复现。训练残差 bias 随窗显著变化，不能稳定迁移。留出集上固定 R 仅有小幅波动；独立标定 pose-R、几何残差 MAP 均使位置误差恶化；直接 NDT-score + prior 迭代 MAP 的 E1 横向/XY中位误差由6.01/12.22 cm变为6.39/14.93 cm，T8横向由8.86变为10.00 cm。该迭代还发生42次线搜索异常，耗时中位/P95/max为1.22/2.61/3.27 s。**当前这些几何融合模型不进入闭环**，但结果不否定经充分空间相关标定的其他几何融合方法。旧 F0/F1 报告“未运行”的结论已被本补充替代。

详细数值、逐帧结果和机器可读产物见 [NM3 补充报告](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/NM3_SUPPLEMENT_20261212.md>)、[PF3 配对结果](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/results/mixture_stage2b_gt_paired.json>)、[F0/F1 评估](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/fusion/F0_F1_geometry_calibrated_eval.json>)。生产实现、默认配置和原始 bag 未改。

## Phase NM4：独立前端精度与系统基线（2026-12-11）

P0 复核 E1 69/69 同 Header GT、atomic更新与扫描时间语义，37帧消费Seed Header晚于Scan；使用同Header插值姿态代替GT上邻姿态投影后，Match横向最大变动0.42 mm，85.8/118.6/197.7 s的prior/Match精度差结论不反转。约23 cm共同纵向参考偏差仍未修正或事后拟合，GT时间敏感性仅作分析。P1-A 复用T8缓存UDF：19/89正常失败全为60次迭代上限。E1独立三个高速弯各10帧实际配准，UDF成功7/9/8，成功交集配对横向改善中位−2.42/+1.10/−0.23 cm；49 s Yaw明显恶化，197.7 s无收益，**当前UDF实现未通过独立高速弯E1b，NO-GO**。85.8 s高速直道+9.61 cm信号不替代弯道目标；没有继续缺点掩码或闭环。

P1-B 复用SIM-1完整约472 s生产EKF/仿真ESKF双臂基线，全程XY RMSE 0.693/0.321 m，高速弯横向P95 1.012/0.346 m；新增高速直道横向P95 0.466/0.258 m。仿真10Hz与外参专用配置不能签核实车默认20Hz，SIM-8B正常闭环仍缺。P2 在四窗36对连续Scan用原始Kistler+Bosch作相对预测，并运行受限2D相邻Scan ICP：预测平移误差中位0.18 cm、ICP 9.28 cm；33个ICP数值成功对中无一改善预测，故该实现无多帧信息增量。详见 [18 NM4报告](adaptive_ndt_20261210/18_NM4_FRONTEND_SYSTEM_RESULTS.md) 和外置结构化结果 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/`。生产源码、默认配置与原始bag未变。

## Phase NM5：高速运动与地图目标偏移（2026-12-11）

复用原始 SIM-0 传感器/GT 与 E1/NM3 冻结数据，92 个每 5 s 取样起点在 0.1/0.5/1/2/5/10 s 的 Kistler+Bosch 相对预测 XY 误差中位分别为 0.11/0.43/0.80/1.65/3.80/10.24 cm；10 s 高速弯15段中位37.7 cm，故 100 ms 仿真理想输入不能外推为长期绝对精度。八帧 native Gaussian PF0/DIRECT7 在 Seed 的分数与原生一致至约0.001%，GT 横向切片的偏移与实际 Match 横向误差同向，固定关联后仍存在；Source 分组未隔离出跨窗可先验剔除的错误结构。当前未找到可归因的单变量候选，暂不修改地图目标或后端。严格 ESKF 无观测多时长传播轨迹、原始结构与逐 LiDAR Deskew 残差对照及20 Hz实车验收仍缺。详见 [19 NM5报告](adaptive_ndt_20261210/19_NM5_ACCURACY_BIAS_RESULTS.md) 和外置结构化结果 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm5_accuracy_bias_2026-12-11/`。

## Phase NM6：输入链反事实（2026-12-11）

[20 NM6 实测](adaptive_ndt_20261210/20_NM6_INPUT_CHAIN_RESULTS.md)在四窗40帧同GT/Seed上完成原生NDT-OMP Source 0.8/0.4/0.2 m及原始CropBox单变量实际align：0.2 m横向中位数有小幅改善，但无逐帧达到5 cm可辨识门；原始全点XY/Yaw退步且耗时长尾大。逐点时间和独立仿真静态几何缺失，分别阻止GT Oracle Deskew与独立地图上限试验。原生DelayedReplay的IMU及IMU+Kistler分支已运行；NM7 在归档精确Header复核完整更新研究臂仍有8–15 cm窗口中位差、最大34 cm，不能作为精确三臂系统结论；稀疏状态插值不是差异的充分解释。外置逐帧数据：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11/`。不重复NM5目标剖面或旧候选。

## Phase NM7：ESKF运动预测与速度耦合（2026-12-11—12）

[21 NM7实测](adaptive_ndt_20261210/21_NM7_MOTION_RESULTS.md)扩展0.2 m Source至E1七窗69帧：五个弯窗逐帧配对横向绝对误差中位改善约0.94–2.57 cm，静止/高速直道窗回退，尚未满足20 Hz及连续闭环资格。同一归档15D初态/P与事件的Kistler+Bosch运动学积分10 s XY中位约0.60 m，原生研究IMU+K分支约1.91 m；速度残差很小，Yaw耦合成为明确机制线索。仅置零Kistler更新的姿态/陀螺偏置增益后，五个研究窗10 s终点XY均下降，但一窗Yaw绝对误差恶化。完整更新研究臂与归档原生轨迹在归档精确Header仍差8–15 cm中位，最高34 cm，**控制臂未合格**，不能宣称生产闭环收益。需同一原生运行同步分支或完整可恢复历史，随后独立连续窗/实车实时验证。外置结果 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm7_motion_2026-12-11/`；生产默认不变。

## Phase NM8：原生重放资格与 Kistler 耦合（2026-12-12）

[22 NM8 结果](adaptive_ndt_20261210/22_NM8_KISTLER_COUPLING_RESULTS.md)更新本阶段实际执行状态。`states.csv` 记录 ROS `now()` 而非状态 Header；同次 SIM-1 偏移 p50/p95/p99 为 3.905/3.945/4.038 ms，85.8 s 旧 runner 的时间标签单变量反事实令 10 s 末位置变化 6.8–12.2 cm，但不同 rosbag 重放的事件到达顺序也会变化，故不能唯一解释旧 8–15 cm 差异。新建从初始化同步驱动的 N0/S0 原生双实例通过 Gate 1：381,562 项逐事件比较零差异。Kistler 15 维右误差 Jacobian 有限差分最大误差 `7.25e-8`。K1/K2/K3 五个旧开发窗固定 LiDAR 10 s 误差变化小且混合，没有独立预测/正常精度准入；K3 全程无 LiDAR 压力运行严重发散，不作为候选。0.2 m Source 在生产 5000 点封顶下 69 帧均收敛，中位横向改善约 0.82 cm，但仅 7 帧达到 5 cm，仍需独立连续窗。短中断恢复、独立多时长预测和真实 Seed 反馈未运行；本阶段不晋级融合候选。机器可读结果在外置目录 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/`。

## Phase FA1：NDT/VGICP 与连续表面前端资格复审（2026-12-12）

FA1 在独立分支 `codex/fa1-frontend-qualification` 完成了真实历史 UDF 类审查、平面插值极值反例、E1/T8 固定输入网格相位哨兵、FastVGICP停止证据复核、NM1公式审查，以及一个 bounded Gaussian patch 新候选的合成与四帧E1筛选。UDF解析梯度正确但网格距离目标会移动真实平面极值；真实相位敏感性已证实，是否解释历史跨窗精度差仍证据不足。VGICP 16个停止失败都在外层索引63，但旧stderr缺失，不能判定最后LM内步失败还是delta停止阈值未满足。新patch候选合成通过、真实小样本不稳定，不扩展全窗或融合。FA1未修改生产前端或ESKF观测模型；方向曲率不能据此称为标定位姿协方差。详见 [FA1阶段报告](adaptive_ndt_20261210/FA1_FRONTEND_QUALIFICATION.md)、[外置结果归档](/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/REPORT.md) 和研究源码 `research/adaptive_ndt_20261210/fa1/`。全量E1/T8/缺块、GN-LM交叉、NDT方向质量指标标定和实时工程阶段明确为NOT_RUN或INSUFFICIENT_EVIDENCE。

## Phase FA2：原生 NDT 支持与连续表面研究（2026-12-12）

[FA2 实测结果](adaptive_ndt_20261210/FA2_NDT_SURFACE_RESULTS.md)复核了完整姿态 T8 GT、FA1 Patch 支持和远点贡献，并验证了保留原生 DIRECT7 支持的有限表面调制候选。UDF 相位影响达厘米级，但不足以解释全部跨窗收益差异；Patch 失败主要与远距离无表面支持点持续贡献有关，最近 32 中心查询未见错误。H1 合成梯度通过，真实 7 帧中 6 帧线搜索异常结束，仅 1 帧优化器成功，停止全量验证及 CUDA/ESKF 工程化。原生 NDT 局部曲率与真实空间块删点敏感性补充 fitness，但不构成标定位姿协方差。外置完整报告、逐帧数据和图表：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/`；源码：`research/adaptive_ndt_20261210/fa2/`。


## Phase FA3：NDT 表面几何配准与优化资格验证（2026-12-14）

[FA3 报告](adaptive_ndt_20261210/FA3_NDT_SURFACE_RESULTS.md)在`codex/fa3-ndt-surface`独立分支执行七帧候选验证。N0原生NDT基线与FA2逐帧精确复现；Python DIRECT7 score/关联固定位姿核对通过。研究信赖域求解器在硬支持切换下未通过收敛门，因此不能把H1-T/N2终点作为精度结果；H1完整`s·G`存在离面极值反例；H2因Seed支持保护拒绝所有外层更新。原生NDT空间块删点位移与局部Hessian影响预测显示有限的方向敏感性信息，但不具标定协方差资格。未通过七帧筛选，故E1/T8完整序列、独立弯、缺失、CUDA及ESKF均NOT_RUN。代码位于`research/adaptive_ndt_20261210/fa3/`，外置逐帧和结构化证据在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/`。

## Phase FA6-R：前端评价资格复核与跨方法误差归因（2026-12-15）

[FA6-R报告](adaptive_ndt_20261210/FA6R_FRONTEND_AUDIT.md)从FA6分支继续，并以用户提交的 `14f50b1` 方向诊断/稀疏回退修复为基础；18项回归通过。修正诊断后，69个固定终点只有G0的6帧支持计数改变，G1-A/B位姿和工程资格未变。重放原生NDT 69帧两次完全一致。用同事件raw innovation恢复的XY Prior代理与NM4历史横向记录逐帧一致，但完整Prior姿态不可用。85.8 s直道的G1-B/UDF约10 cm相对NDT改善主要将误差拉回Seed/Prior附近；三个高速弯没有稳定G1-B收益，UDF成功交集为−2.42/+1.10/−0.23 cm。没有建立非GT可识别的跨场景互补机制，因此联合候选及T8扩展均NOT_RUN。逐帧数据、结构化门和图表在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/`，研究源码在 `research/adaptive_ndt_20261210/fa6r/`。

## Phase FA7-R: motion contract and UDF local direction (2026-12-15)

SIM-1 extrinsics were corrected to the simulator-confirmed 3.157m Kistler arm; the former 1.557m FA7-M motion attribution is superseded. Full SIM-1 NDT Header scoring shows repeat-route lateral bias, but physical surface offsets remain insufficiently supported. UDF’s 40/40 GT-oracle descent is not estimate-only correction: its own gradient lowers UDF energy without consistent lateral GT improvement. No local correction or joint matcher is admitted. See [FA7-R report](adaptive_ndt_20261210/FA7R_RESULTS.md) and [external archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/REPORT.md>).

## Phase FA9: prior-map geometric consistency and localization ceiling (2026-12-16)

The FA8 shadow-state trace was re-scored on its Estimate Header axis without another long replay. The FA9 independent-map counterfactual rebuilt Map-B from non-held-out SIM-0 scans, then applied the same PCL 0.8m VoxelGrid to raw Map-A and Map-B before identical native NDT. The first static recorded-seed frame moved from 37.6cm Map-A XY error to 2.1cm against the same Header GT; on a separate 785-frame held-out route pass, Map-B reduced XY median/P95 from 23.9/56.8cm to 7.4/18.9cm, with 785/785 supported convergence in both arms. This is strong evidence that map/observation geometry can dominate the residual, but Map-B shares the simulator, GT and extrinsic chain and is not physical truth or a production map certification. An initial custom-voxel comparison is explicitly invalidated. See [FA9 results](adaptive_ndt_20261210/FA9_MAP_CONSISTENCY_RESULTS.md), [external report](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/REPORT.md>) and reusable code in `research/adaptive_ndt_20261210/fa9/`.

## Phase FA10: Map consistency × backend attribution (2026-12-16)

[FA10 results](adaptive_ndt_20261210/FA10_MAP_BACKEND_RESULTS.md) pair the 15-frame static Map-A/B sequence and recompute 1,984 archived ESKF LiDAR update matrices. Map-B reduces static median absolute XY error from 37.6 cm to 1.50 cm; the first accepted ESKF Map-A update moves the replay frontier 29.93 cm in XY, reproduced by logged K·innovation to 0.060 mm. The formal FA9 preceding-lap route comparison passes 785/785 paired identity/support/convergence checks and has median lateral absolute-error gain 6.30 cm (positive is Map-A minus Map-B). Production EKF source/logs show a gated NDT path and unchanged short-window output, but throttled diagnostics do not reveal exact per-pose acceptance counts. Full Map-B ESKF replay and Map-A-rigid rematch remain NOT RUN. External bundle: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa10_map_error_decomposition_2026-12-16/`.

## Phase FA11: Map-B observation-to-ESKF transfer (2026-12-16)

[FA11 results](adaptive_ndt_20261210/FA11_MAPB_ESKF_TRANSFER.md) complete a same-process native C++ ESKF primary/shadow replay on the FA9 785-frame heldout Map-A/Map-B pose pairs. At the first intervention, scan-time state and 15D covariance were identical; all paired interventions were applied to both branches with zero event identity mismatch. On 6,979 common true Estimate Headers, the Map-B arm reduced ESKF XY RMSE from 29.46 cm to 8.58 cm (20.88 cm, 70.9%); high-speed-bend lateral P95 improved from 36.24 cm to 17.12 cm. Descriptive same-header backend/frontend XY transfer ratio was 0.958. Two of 13 physical 50 m high-speed-bend segments worsened laterally by at least 5 cm, and yaw median had a small regression. F3 no-LiDAR ended LOST and is only a limited prediction reference; F0's legacy `stamp_ns` is not qualified as Estimate Header. This is fixed-observation transfer, not closed loop or production approval. Map-B shares SIM-0 GT/TF/sensor assumptions. Full event, frame, segment and figure archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/`.

## Phase FA12: Map-B closed-loop and residual attribution (2026-12-17)

[FA12 results](adaptive_ndt_20261210/FA12_MAPB_CLOSED_LOOP_RESULTS.md) completed one actual Map-A and one Map-B NDT→ESKF→Seed replay using the qualified short-window input. Both passed single-run input/init/window checks but remain `DIAGNOSTIC_ONLY`; Map-B sensor receive counts matched, while Map-A logged no input drops but lacks exact receive-count instrumentation. The single-run closed-loop sample did not retain FA11 fixed-observation XY RMSE: lateral quantiles improve, but XY, longitudinal and yaw worsen. State samples are about 6.6Hz and the arms have no exact Estimate Header overlap; FA11 fixed Match Headers also have zero exact overlap with live NDT outputs (nearest absolute offset about 50ms). Therefore map-to-system closed-loop transfer and the cause of the large longitudinal discrepancy remain unqualified. No production changes, covariance edits, or 20Hz claim. External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12_mapb_closed_loop_2026-12-16/`.

### FA12-R2 SIM-1 timestamp and short-window qualification

[FA12-R2 audit](adaptive_ndt_20261210/FA12R2_SIM1_TIMESTAMP_QUALIFICATION.md) enforces a simulation-only runtime configuration: SIM-1 instantaneous fusion/extrinsics, original SIM-1 ESKF parameters, external research NDT/ESKF overlays, and the original SIM-1 bag. Three 82.994 s post-initialization short-window replays all passed initialization and complete-input checks, but the strict repeatability gate failed: cross-topic ESKF event order diverged, 501/509 of 829 same-Header LiDAR matches differed from run 1 above `1e-6`, and the maximum intermediate position difference was 4.29 cm despite only 0.2 mm final-vector spread. Map-A/B closed-loop comparison is therefore `NOT_RUN`; do not reuse these runs as accuracy evidence. The real-car v1 50 ms static-fallback issue remains source-level evidence only and is not part of the SIM-1 test configuration. External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r2_timestamp_baseline_2026-12-17/`.

### FA12-R3 actual Map-A/Map-B closed-loop diagnostic

[FA12-R3 results](adaptive_ndt_20261210/FA12R3_CLOSED_LOOP_RESULTS.md) complete one full Map-A and one full Map-B SIM-1 `NDT → ESKF → own Seed` diagnostic on the same certified 391.476 s post-initialization input. Both pass input, initialization, and full-window checks; Map-B epoch 1 begins exactly at the predeclared scan Header. At the 79.5 s held-out validation interval, sampled ESKF XY RMSE is 29.73 cm with Map-A and 9.83 cm with Map-B; accepted NDT Match RMSE is 31.57 cm and 9.90 cm. High-speed-bend ESKF lateral P95 changes from 38.61 cm to 19.87 cm. Single run per arm remains `DIAGNOSTIC_ONLY`; state trace is about 6.6 Hz, and no repeated-performance confidence interval or 20 Hz qualification is claimed. A runner prepared-input reuse check was corrected to pass the already-qualified 6.78 ms record/Header barrier delay while retaining the production 20 ms delivery limit. External archive: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r3_mapb_closed_loop_2026-12-17/`.
