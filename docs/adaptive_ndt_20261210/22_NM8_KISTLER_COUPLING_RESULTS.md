# Phase NM8：原生重放资格与 Kistler 耦合实测

日期：2026-12-12。研究仓库：`/home/ltc/flyagle/eskf_localizer`。完整运行数据、MCAP、逐事件 trace 和构建产物位于外置卷 `phase_nm8_kistler_coupling_2026-12-12/`。生产工程、默认配置、原始 bag 和地图保持不变。

## 结论先行

`states.csv` 的首列确实是 ROS `now()`，不是滤波状态的 `e.x.stamp_ns`。同次 SIM-1 输出显示偏差中位数约 3.905 ms；在高速段其运动尺度可达约 10–20 cm。只改旧 runner 初始时间标签，在 85.8 s 窗口令 10 s 终点变化 6.8–12.2 cm，证实时间标签会实质影响稀疏恢复实验，但它不能单独解释旧 NM6/NM7 的 8–15 cm 差异。

本轮建立从初始化开始、相同事件驱动的原生 N0/S0 镜像运行，381,562 次逐事件/状态比较零分歧，Gate 1 通过。独立重放并非完全可重复：不同 bag play 的到达顺序在最早几条消息后已经分叉。因此旧 runner 的时间戳、低精度状态序列化、事件到达顺序和不完整 manager/replay 历史都是已证实的归档复现风险；现有证据不能唯一归因旧 8–15 cm 差异中的各项占比。

Kistler 观测模型的 15 维右误差 Jacobian 通过有限差分。K1（冻结直接姿态增益）、K2（冻结直接陀螺偏置增益）、K3（两者都冻结）在同一全程传感器输入中完成 shadow 消融。五个 NM7 开发窗的固定 LiDAR 10 s 误差变化很小且正负混合，没有独立验证窗通过运动准入；因此不保留正常定位算法候选。K3 的全程无 LiDAR 压力运行发生严重发散，表明“同时抑制姿态和 bias 更新”会破坏长时预测稳定性，不能作为可部署解耦。

## 阶段结果与证据分类

| 问题 / 实验 | 结果 | 分类 |
|---|---|---|
| 状态 trace 时间语义 | 写 ROS `now()`；不是状态 Header。p50/p95 `3.905/3.945 ms`，p99 `4.038 ms`；默认浮点格式另有量化影响。 | VALID_POSITIVE（时间敏感性） |
| 旧 NM6/NM7 8–15 cm 差异的唯一根因 | 时间标签反事实产生 6.8–12.2 cm 终点变化；独立 bag replay 到达顺序不同；旧 checkpoint 缺完整 replay/manager 状态。单项贡献无法拆分。 | INSUFFICIENT_EVIDENCE |
| 原生 N0/S0 镜像资格 | 从初始化同步喂入相同事件，381,562 次比较零差异。只证明同次运行镜像一致，不证明独立 rosbag 重放顺序稳定。 | VALID_POSITIVE |
| Kistler Jacobian | 15 维、x/y/xy、多个运动状态中心有限差分，最大绝对误差 `7.2491e-8`，门限 `1e-6`。 | VALID_POSITIVE |
| K1/K2/K3 正常固定 LiDAR | 五个旧开发窗 10 s 误差的变化厘米级、方向混合；未超过基线重复性/评价分辨能力，未做独立验证。 | VALID_NEGATIVE（当前候选） |
| K3 无 LiDAR 长时传播 | 完整 466 个状态点、97,780 条相同事件身份输入；K3 在约 35.1 s 后开始明显偏离、约 44.1 s 达百米级，最终 XY RMSE 约 435.6 m，而 K0 约 68.1 m。该运行无 LiDAR 恢复后缀，不是 0.5–5 s 中断实验。 | VALID_NEGATIVE（K3 长时压力条件） |
| 短时 LiDAR 中断与恢复 | 本轮未执行预登记 0.5/1/2/5 s outage/recovery 矩阵；不得从无 LiDAR 全程运行推断恢复表现。 | NOT_RUN |
| 独立 0.1–10 s 运动验证 | 五个历史 NM7 窗仅用于开发复算；没有预先独立划分的新场景多时长验证。 | NOT_RUN |
| 因果 P / Kistler 共用角速度噪声量化 | 运行可记录 held-IMU Header；本轮失败的初始化尝试没有有效状态输出。共享采样造成的过程/观测噪声交叉项仍未定量。 | INSUFFICIENT_EVIDENCE |
| 0.2 m Source + 生产封顶 | 精确复现 `seed=42` 的 5000 点封顶，69/69 收敛。弯窗有小幅改善信号，但逐帧 5 cm 改善仅 7/69，且包含静止/直道反例，尚无连续独立窗口。 | VALID_POSITIVE（筛选信号）；INSUFFICIENT_EVIDENCE（晋级） |

## 时间戳与重放复核

`publishStatus()` 在写 CSV 首列时调用 `now()`，而状态对象自身带有最近传播传感器 Header `e.x.stamp_ns`。同次 MCAP 将 3,126 条状态 trace 与 Header-stamped prediction 配对；时间偏差 p50/p95/p99 为 `3.905/3.945/4.038 ms`，范围 `−6.028..+12.389 ms`。四个高速窗按速度换算的位移尺度约 `10.8–19.7 cm`；这是时间标签的运动尺度，不是直接测得的定位误差。

在旧 85.8 s 研究 runner 中，只把初始状态时间标签换为同次输出匹配的真实 Header，保持初始 nominal、旧稀疏 P、held IMU、事件列表/顺序和二进制不变，10 s 位置分别变化：IMU-only `11.899 cm`、IMU+Kistler `12.214 cm`、全更新 `6.771 cm`。这是有效的 runner 敏感性反事实，不是原生滤波器复现。

新的原生运行从初始化开始同步驱动两份相同 estimator，N0/S0 完整状态、P、事件决策逐条完全一致。另一方面，原生首轮和稍后的 K1 rosbag 独立重放在第 5 个输入事件（0-based index 4）已出现顺序差异：一个先收到 Wheel，另一个先收到 IMU。因此不能把不同 rosbag play 的轨迹差直接归因算法。后来用于 held-IMU Header 诊断的慢速尝试没有接受初始化位姿、输出文件为空，归类 ENGINEERING_INVALID；不参与任何算法结果。

## Kistler 模型与消融

误差状态次序为 `[δp_map, δv_map, δθ_right_body, δbg, δba]`。当前模型为 `h=A[Rᵀv+(ω_held−bg)×l]`。通过生产 `inject()` 做全 15 维中心差分，包含 x-only、y-only、双轴，以及静止、直行、左右转、非零 roll/pitch/bg/横向速度场景；最大绝对 Jacobian 误差小于 `7.3e-8`。这排除了本轮覆盖点上的确定性符号/坐标 Jacobian 错误，但不验证运行时外参、传感器时间同步、噪声独立性或状态估计统计一致性。

五窗 10 s 固定 LiDAR 配对中，K1 的 XY 误差变化为 `−0.005、+0.182、−1.132、−0.004、−1.399 cm`；K2 为 `+0.478、+0.122、−0.270、+0.059、−0.183 cm`；K3 为 `+0.995、+0.323、−1.326、+0.066、−1.534 cm`（负值表示候选误差降低）。方向与幅度均不足以证明正常闭环收益。Yaw/横向有单窗变化，存在交换；145.3 s 的反例保留在逐窗 CSV 中。当前结果不支持“姿态更新单独导致漂移”或“bias 更新单独导致漂移”的稳定因果结论。

K3 无 LiDAR 全程压力实验中，候选最终严重发散，K0 也表现出大幅无绝对观测漂移。它仅说明 K3 不适合作为长时间无 LiDAR 姿态/bias冻结机制；不是短时中断鲁棒性或恢复收益证明。正常固定观测窗中没有显示明显异常拒绝增加，但未完成计划的短时 outage 与恢复评估。

## Source 5000 点封顶副线

既有 NM6/NM7 runner 没有生产的 5000 点随机封顶，故旧 0.2/0.4 m 结果不能直接代表部署点数。本轮独立对 69 帧按生产 CropBox、PCL VoxelGrid 和 `mt19937(seed=42)` 保留最多 5000 点后比较。0.8/0.4/0.2 m 三组均 69/69 收敛。相对生产 0.8 m，0.4 m 的横向绝对误差中位改善 `0.038 cm`，35 帧改善、34 帧恶化，没有帧达 5 cm；0.2 m 中位改善 `0.816 cm`，45 帧改善、24 帧恶化，7 帧达 5 cm。0.2 m 总处理（不含 PCD 读取）P50/P95/max 约 `19.51/27.98/31.04 ms`，比 0.8 m 小幅增加。结果支持进一步扩大独立连续窗资格验证，不足以改默认 0.8 m，也不构成 20 Hz 整链签核。

## 机制判断

Kistler 速度创新/跟踪准确，不等于世界系长期位置准确：速度是局部车体量，长时位置误差还受姿态方向误差积分、偏置、初始航向、车体到 IMU/传感器杆臂、延迟重放顺序和绝对观测约束影响。Jacobian 正确性通过，不足以证明杆臂配置和时间语义正确；本轮没有在一份有效新运行中量化 held-IMU 与 Kistler Header 差、外参误差或共享角速度过程噪声与观测噪声的交叉协方差。无 LiDAR 条件下绝对平移/航向可观测性不足是结构性限制，但不能仅凭此断言 Kistler 对姿态的所有修正都错误。

由于固定 LiDAR 精度没有跨场景增益，K3 长时传播出现严重反例，当前不提出受限增益生产候选，不进入真实 Seed 反馈闭环。下一阶段若继续，应先为短 outage 创建可通过初始化的有效固定事件窗口，并明确持久化事件顺序/运行参数；正常精度目标仍优先于无限时长无 LiDAR 压力测试。

## 复现与验证

研究工具和运行器入口见 [`nm8/README.md`](../../research/adaptive_ndt_20261210/nm8/README.md)。外置 `REPORT.md`、`plan.md`、`manifest.json`、`timestamp_audit.json`、`native_shadow_qualification.json`、`first_divergence.json`、`jacobian_validation.json`、`coupling_ablation.csv`、`motion_horizons.csv`、`fixed_lidar_comparison.csv`、`negative_results.md`、`observability_analysis.md` 与 `SHA256SUMS` 保存机器可读证据和 NOT_RUN 边界。构建后 CTest 为 9/9 通过；`git diff --check`、Python 语法检查和结果复算通过。完整实车 20 Hz 资格、SIM-8B 正常闭环缺口及真实 Seed 反馈不属于本轮已验证结论。
