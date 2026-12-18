# I10-P4：LiDAR 倾斜姿态观测可靠性阶段结果

日期：2026-12-06
基线：I10-P3 `22f7226`，分支 `codex/i10p3-state-information`
数据边界：I10-P3 固定回放归档；无配准器运行、无 Seed 回灌、无独立绝对位置真值。

## 结论

本轮修复并测试了部分观测的残差、Jacobian、协方差和自由度一致性，并完成 G1 固定观测的 A1 精确 XYZ+地图水平航向消融和 A2 Roll/Pitch 标准差 3° 消融。实验显示：412–420 s 的 pitch 变化与后续 G1 Roll/横向速度异常响应在时序上相邻；降低倾斜直接观测权重能部分改变该响应，但没有阻止后续定位失效。A1 还改变了门控准入集合并比 A0 更早进入 LOST，因此不能作为可靠性改进。A2 的 LOST 仅比 A0 晚约 1.08 s，证据不足以支持收益。

保留 I10-P2 G0 CUDA-NDT + `calibrated_fixed` 作为工程基线。本轮没有候选通过高速弯道门禁，也没有生产 GO 结论。结论只适用于所录制 G1 固定观测序列，不能推断前端错配原因、闭环 Seed 恢复能力或绝对定位精度。

## T0：实现与门控契约

无投影时保留原始 6D 测量路径。投影测量先执行整帧 Header、坐标系、刚体位姿、匹配有效性和元数据检查，再对残差、Jacobian、R 一起投影，并按投影维数使用相应 NIS 阈值。物理门仅检查投影后纯位置或纯姿态行。A1 使用地图水平航向 `atan2(R(1,0), R(0,0))`、航向环绕和在右扰动误差下的中心有限差分；位置行保留 IMU/base 杆臂 Jacobian。新增测试覆盖非零 Roll/Pitch 的有限差分及“排除超限倾斜分量、仍允许 XYZ+航向更新”的情况。

A1 同先验原 6D 反事实比较：3398 条诊断中，3111 条输入通过全帧检查并按 4D 模型接受，287 条无效元数据被拒；有效帧中 2819 条同时通过完整 6D 与投影门，292 条仅投影门通过，0 条仅完整 6D 门通过。因此 A1 不只是去掉倾斜直接观测，它额外接纳了 292 条完整 6D 门会拒绝的观测。其轨迹差异不能归因于姿态权重单一因素。

A2 保留 6D 门控，Roll/Pitch 标准差由 1° 改为 3°，Yaw 仍为 1°，位置 R 不变。280–450 s 内 3398 条中 3053 ACCEPT、57 PHYSICAL_GATE、1 REFERENCE_GATE、287 INVALID_MATCH_OR_METADATA。相同先验下，3053 条两种门控都通过，343 条两者都拒绝，只有 2 条仅投影/活动空间通过。统计显示 A2 没有出现 A1 那样的大规模投影准入变化。

A2 event trace 记录 4096 个带事件 ID 的 LiDAR 插入及最终决策，归档解析到 4096 条最终决策，更新修订数为 0。A1 是较早启动的记录，原 trace 缺少逐事件 ID/重放修订载荷；A0 复用 P3 记录。因此逐历史修订的闭合结论仅适用于 A2 这份新 trace，不能外推到旧 A0/A1 trace。

## T1：前端定向复现边界

I10-P2 的 G1 MCAP 只包含位姿匹配结果和传感器/ESKF 输出，没有保存相应 Deskewed Scan 或 ROI 快照。归档也没有可核验的点集标识，故无法对 412–420 s 做同 Scan、同 ROI、同候选 Seed 的 CUDA-NDT/small_gicp 对照。本轮未将生产 EKF Seed 或错误最终匹配位姿伪装为原候选 Seed，也未补跑 430 s 的完整 small_gicp 前缀。异常配准成因仍未被前端隔离实验确认。

## T2：固定观测结果

实验从现有 G1 发车初始化历史连续回放，播放 280–490 s 窗口；不启动匹配器，所有组使用相同记录的 G1 位姿观测及 IMU/速度事件，前端无 Seed 反馈。A0 为原全 6D 更新；A1 在 280–450 s 使用精确 XYZ+map-yaw 4D 更新，之后恢复 6D；A2 在同一 Header 窗口使用完整 6D、Roll/Pitch σ=3°。

| 观测区间 | A1 相对 A0 横向位置差 P95 | A2 相对 A0 横向位置差 P95 | A1 Roll 差 P95 | A2 Roll 差 P95 |
|---|---:|---:|---:|---:|
| 410–415 s | 0.131 m | 0.037 m | 0.404° | 0.220° |
| 415–420 s | 0.994 m | 0.692 m | 5.760° | 4.493° |
| 420–450 s | 1.306 m | 0.602 m | 6.590° | 2.976° |

415–420 s 的 G1 IMU/状态分析显示真实 pitch 变化约 −1.84°；A0 的 Roll 变化约 −4.33°、横向速度增加约 1.25 m/s。A1 在同窗 Roll 变化约 −0.21°、横向速度峰值约 0.13 m/s；A2 Roll 变化约 −1.96°、横向速度峰值约 0.56 m/s。420–450 s，A2 横向速度峰值约 1.11 m/s、重力补偿水平加速度 RMS 约 0.47 m/s²；它减弱了 A0/A1 间姿态分歧的一部分，但没有消除后续横向运动。倾斜降权只说明滤波对该观测方向的响应发生改变，不证明谁的姿态或位置更接近真值。

同一 P4 修复版本中，A0 在 457.350 s 进入 DEGRADED、459.350 s 进入 LOST；A1 在 451.015 s / 453.015 s 进入相应状态，之后短暂恢复再度失效；A2 在 458.430 s / 460.430 s 进入相应状态。A2 相比 A0 仅延后约 1.08 s。A1 在屏蔽期内限制 Roll/横向速度传播，但恢复全 6D 后很快失效，且早于 A0；这不是持续定位可靠性的改进。

A1/A2 相对 A0 的轨迹差仅作固定观测机制比较。A2 在 460 s 后与已 LOST 的 A0 分离迅速放大，后续米级/百米级偏差不应纳入正常运行精度统计。

**干预窗口边界补充：**A1 与 A2 的倾斜观测干预均在 450 s 结束，并从 450 s 后恢复原始 6D 策略；两组首次进入 LOST 分别为 453.015 s 和 460.430 s，均发生在恢复原策略之后。A2 在干预期间减弱了异常姿态和横向速度响应，但现有固定观测结果没有证明状态精度、持续可靠性或闭环定位收益改善；A1 不晋级，A2 仅保留作条件验证候选。

## T3：动态、高速及生产比较门禁

P3 G0 固定观测协方差回放 650–870 s 的最高车速约 19.86 m/s，不覆盖本轮要求的 >25 m/s 高速弯道。历史 I9 Loop8 A/legacy_fixed 记录包含约 30.46 m/s 峰值，但配置与当前 P4 基线不同，不能替代 calibrated_fixed 的候选验证。没有候选在 T2 证明可靠性改善，因此本轮不运行 T3 高速闭环，也不做新的生产 EKF 替代对照。GNSS 仍不具备本轮独立绝对真值资格。

P3 G0 的 XY R 固定观测对照亦未显示小 R 带来可信精度收益：在约 19.86 m/s 的已有窗口中，R=0.05 与 0.25 的相对轨迹 RMS 差约 0.045 m，R=0.01 约 0.074 m；该结果是候选之间的状态差，不是绝对误差。它支持继续保留校准固定基线，不支持借由平滑或更强约束宣称精度提升。

## 验证与交付

- P4 外置卷 Release overlay 编译成功；五个现有 CTest 目标全部通过，包含 `test_lidar_manager` 的新投影门/Jacobian 用例。
- Python 分析脚本语法编译通过（缓存写入 `/tmp`）；A1/A2 使用当前同一脚本重新计算，配对覆盖率均为 100%。
- 可复现入口在本仓库的 `research/i10p3/run_fixed_backend.py`；A1 使用 `config/i10p4/A1_xyz_yaw.yaml` 与 `--ablation xyz_yaw`，A2 使用 `config/i10p4/A2_tilt_3deg.yaml`、`--attitude-stddev-deg 3 3 1`。两组均为 `G1 --duration 490 --static-start-s 280 --static-end-s 450`，并指定 `--archive /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p4_lidar_attitude_2026-12-06 --overlay /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p4_lidar_attitude_2026-12-06/install/eskf_localizer`。分析入口为 `research/i10p4_analyze.py` 和 `research/i10p4_replay_decisions.py`；MCAP 提取复用 `research/i10p3/extract_ros_outputs.py`。
- 归档目录：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p4_lidar_attitude_2026-12-06/`。包含 P4 Release 构建、日志、A1/A2 MCAP、manifest、事件 trace、CSV 提取和分析摘要；未复制原始 bag 或地图。
- 关键目录：`replays/R-G1_A1_xyz_yaw`、`replays/R-G1_A2_tilt_3deg`、`analysis/A0_G1_baseline`、`analysis/A1_xyz_yaw`、`analysis/A2_tilt_3deg`。
- 当前源代码只增加诊断投影更新及研究配置/报告，没有改变默认 6D 路径、滤波噪声或门控阈值。

## 阶段判定

- A1 精确 XYZ+Yaw：**NO-GO** 作为可靠性候选；机制干预明显，但完整门控反事实显示准入集合变化，且 LOST 更早。
- A2 Roll/Pitch σ=3°：**Conditional GO** 仅用于后续离线诊断；当前数据不足以证明可重复定位收益，不进入高速闭环或生产链路。
- 基线：保留 I10-P2 G0 `calibrated_fixed`，不改变默认协方差及 6D 更新。
- 生产准入：**NO-GO / 未验证**。未覆盖高速动态、无独立绝对参考、无 T1 同输入配准复现，也未完成 A2 重复性或闭环 Seed 反馈验证。
