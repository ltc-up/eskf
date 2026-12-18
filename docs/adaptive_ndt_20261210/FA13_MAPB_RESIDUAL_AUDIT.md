# FA13：Map-B 闭环剩余误差离线归因

## 范围与证据

本轮没有启动回放。离线重算使用 FA12-R3 的 Map-B `diagnostic_v2` 运行、其实际 Header 轨迹和 SIM-1 `sim0_ground_truth_map_base.csv`。验证窗口为 Header `[1796629460668958976, 1796629540669686016]`，长度 80.0007 s。GT 统一到 `base_link`；ESKF 状态位置按已验证的 Bosch IMU 杆臂 `(1.465, -0.172, 0.353) m` 转为 base_link。NDT Match 本身是 base_link。FA12-R3 的 Map-B epoch 1 首个 Scan Header 和预注册切换 Header 一致。

复用了 FA12-R3 的逐帧 match/state、event_trace、seed_trace、state_trace，FA11 的 GT 插值和 50 m 物理弧长方法，以及 FA10 独立 NDT/LiDAR 更新矩阵重算结论。相关既有结论：FA10 首次约 29.93 cm XY 修正由创新和 K 解释，1984 次更新的重算 K 与记录一致；FA11 固定观测 Map-B 前端/后端 XY RMSE 9.92/8.58 cm，高速弯横向 P95 17.12 cm，13 个 50 m 高速弯段中 2 段横向恶化至少 5 cm；FA12-R2 已证明 SIM-1 事件次序存在运行差异；FA12-R3 每臂仅单次，不能估计运行间波动。

FA12-R3 Map-B 主要输入 SHA256 为 `382298545eb721f08b93b45287d713ec970d226b39ab7c1aaaf6667b47a79ff1`。本轮读取数据 SHA256：`map_b_match.csv` `6c55ddb89e695b4f03bc92a39b720e22ac30fc66673373b40d2edd8e2d974686`；`map_b_state.csv` `c9f8f9b53f595844ba94352c2a32fe147beb5c2708c932d592d9be7da7456e68`；Map-B `event_trace.csv` `7eedac39bb78231a37c14cc4710d13866e893360fc79de3dcc37a7ab08ca3767`；`seed_trace.csv` `ff332fc4691c188a551d79dc217ad45a919aa56aa330eaad498e4a040111ba2e`；`state_trace.csv` `9a59dc27a2f2b08b83c3f0c87507fb8f322b2a4774c0a4908a4e6544348ac3ef`；GT `6731a8bd79e78d07c8766bd7a93ed0c868fd99c28267dde29a53923afa25ad99`。

## 时间链与频率

Map-B 实际消费的是经过启动屏障认证的 prepared barrier MCAP，不是原始 bag；两臂共用同一 barrier 输入 SHA256，初始化记录/Header 屏障差 6.78 ms，满足当时资格门。Barrier MCAP 元数据覆盖 396.475 s，记录 455,866 条；单一 `/clock` 约 250 Hz。三路原始雷达点云消息数分别为 front 3,949、left 3,947、right 3,932，约 9.92–9.96 Hz（整包平均；不是目标 80 s 窗口的实测频率）。Fusion Source 话题没有留独立计数，因此不能单独量化三路输入配对后 Source 的频率。

Map-B 验证窗有 798 条 NDT 输出/ESKF LiDAR 事件，Header 事件间隔 P50/P95/max 为 99.998/100.172/200.012 ms，约 9.99 Hz；相对 80 s 的 800 个 10 Hz 时隙，存在两次约 200 ms 间隔。全程 NDT 栈日志有 3,859 个输出（epoch 0 为 3,061，epoch 1 为 798），资格记录确认 ESKF 收到 3,859 条 NDT Pose，验证窗 798 条均被接受并融合。历史有效配置审计为 PASS，研究 NDT overlay 为 OMP DIRECT7、1.5 m 分辨率、0.8 m Source leaf，ESKF 用 SIM-1 仿真融合和外参、原生 PoseWithCovarianceStamped 闭环。周期性控制台耗时抽样的 Match P50/P95/max 为 8/36/54 ms，但没有逐 Scan Header 耗时或 NDT 迭代数；这些抽样不能用于确定性 20 Hz 签核。现有计数无法把验证窗的两次间隔归到 Fusion 输入配对、NDT 内部跳帧或输出传输中的某一环节；也不能由 Match 输出反推出 NDT 算法实际处理了每个 Source。

验证窗 ESKF 事件轨迹有 IMU 8,000、Kistler 8,000、LiDAR 798 条，分别约 100、100、10 Hz。输入 bag 的 Bosch IMU/Kistler/Wheel 约 100 Hz，VectorNav IMU 约 250 Hz。研究 `seed_trace` 有 7,642 行，Header 间隔 P50/P95/max 为 10.002/10.274/20.252 ms，约 95.5 Hz。源码中 Seed 和正式 Estimate 使用同一 10 ms Header 栅格门；因此该轨迹证明状态/Seed 路径接近 100 Hz 的发布调用能力，但不等价于 ROS 订阅端实际接收数。

研究 `state_trace` 只有 532 行，间隔以 100/200 ms 为主，约 6.65 Hz。源码确认它由 `publishStatus()` 中至少 100 ms 的研究记录门控，并且只有估计 Header 比上次记录更新时才落盘；它不是 100 Hz 输出话题的记录。故 FA12-R3 的 6.6 Hz 是状态诊断轨迹采样率，不能解释为滤波状态更新频率。三类时间必须分开：MCAP record time/`/clock`、传感器及 Scan Header、ESKF 物理状态 Header；本轮评价均按物理 Header 和已验证的 GT 插值，不按 CSV 行号配对。

## Map-B 空间误差与高速弯

532 个记录状态的 XY RMSE/P50/P95/P99/max 为 9.83/8.25/17.01/24.19/27.15 cm；横向为 6.92/4.09/12.22/20.02/21.51 cm，纵向为 6.98/4.52/14.00/23.58/27.15 cm；Yaw 为 0.1055° RMSE、0.0818° P50、0.1829° P95、0.2641° max。有符号均值为横向 +1.70 cm、纵向 −1.90 cm、Yaw +0.0236°。去均值后横向 RMSE 6.71 cm、Yaw RMSE 0.1028°，因此总体结果不是由单一常量平移/航向偏置解释。

沿用 FA11 的高速弯定义（速度≥25 m/s 且 |曲率|≥0.005 m⁻¹），112 个稀疏状态样本的 XY RMSE 10.40 cm，横向 RMSE 8.66 cm、P95 19.88 cm、最大 21.51 cm；纵向 P95 10.16 cm，Yaw RMSE 0.1264°、P95 0.2136°。横向滞后 1 个状态样本（约 200 ms）的相关系数为 0.995；连续 `|lateral|≥10 cm` 最长 30 个样本，约 5.8 s，不像孤立单帧尖峰。

按 GT 累计物理弧长分成 50 m 段，验证窗经过 57 段。最差连续高误差段为 segment 222（12 个状态、9 个高速弯状态）：横向绝对中位 19.54 cm、P95 21.48 cm、XY RMSE 19.18 cm；其后 segment 223（10/10 弯）：横向中位 12.84 cm、P95 19.36 cm。持续次高段为 segment 241（8/8 弯，横向中位 11.23 cm）及 242（8/8 弯，10.43 cm）。因此 19.9 cm 的整体高速弯 P95 主要由有限的连续空间段和持续偏差抬高，不能当成各弯均匀分布的噪声。

FA11 固定观测的两处横向退化高速弯段正是 241、242：其 Map-B 横向绝对中位分别 10.12、8.67 cm（比 Map-A 恶化 8.28、5.95 cm），但 XY 中位改善 14.26、14.01 cm，主要来自纵向误差大幅下降。FA12-R3 Map-B 在同一物理弧长编号继续出现约 10–11 cm 横向偏差，支持“重复位置相关的侧向误差”判断；但 FA11 是固定观测，FA12-R3 是单次 Seed 闭环，不能据此宣称同一地图缺陷的严格因果复现。segment 222/223 是本次闭环内更大的横向误差热点。

用 GT 物理速度/姿态计算运动分组：高 yaw-rate `|r|≥0.2 rad/s` 的 188 点横向绝对 P95 为 17.82 cm，低 yaw-rate `<0.05 rad/s` 的 267 点为 12.00 cm；但这两个分组仍受空间位置混杂。纵向加速度绝对值 `≥1.5 m/s²` 的 194 点横向 P95 为 11.29 cm，低于 0.5 m/s² 的 269 点为 12.10 cm，因此简单加速度大小不能解释尾部。按曲率变化率中位数二分，横向 P95 约 12.73/12.18 cm，差别也小。GT 侧滑角估计 424/532 点小于 1°，其余 108 点为 1–2.42°，没有 ≥3° 样本；1–3° 组横向 P95 19.03 cm，提示部分尾部可能与弯中侧滑/转弯过程共现，但它与弯道位置高度相关，现有单圈证据不能独立归因。

## 同 Header 前后端与 Seed 反馈

以真实 Match Header 为目标，在相邻记录状态 Header 间插值（796/798，覆盖 99.75%；括点宽度 P50/P95/max 199.95/200.05/200.22 ms）后，前端 Match 与 ESKF 状态的 XY RMSE 分别为 9.90/9.52 cm，横向 RMSE 为 5.95/6.52 cm，纵向 RMSE 为 7.91/6.94 cm，Yaw RMSE 为 0.0572/0.1076°。主要横纵向数字已统一投影至同一时刻的 GT 车体坐标；yaw 以端点绝对 estimated yaw 环绕插值后再减目标 GT yaw，原先对 yaw error 直接线性插值的口径保留在同 Header CSV。配对逐帧 XY 绝对误差改善中位为 −0.42 cm；376 帧改善、420 帧恶化。该结果是描述性前后端差，不是 Kalman 增益或因果更新贡献。稀疏状态插值括点约 200 ms，真实误差仍包含轨迹重建的不确定性。

在配对高速弯子集（174 个 Match Header）中，Match/ESKF 插值 XY RMSE 为 8.07/9.65 cm，横向绝对 P95 为 11.42/17.10 cm，Yaw RMSE 为 0.0694/0.1289°。原始 532 状态统计的弯道横向 P95 是 19.88 cm；样本口径不同，不能互换。

历史复算的 Seed-vs-Scan 数字（XY RMSE 38.23 cm、Yaw RMSE 0.192°）把不晚于 Scan Header 的 Seed 与 Scan 时刻 GT 直接相比，混入了 Seed 到 Scan 的真实运动；这些数字不能作为 Seed 状态误差，也不能证明 NDT 将它拉回。FA13-A2 的同 Seed 798 帧对齐到 Seed 自身物理 Header 后，XY/Yaw RMSE 为 9.81 cm/0.1044°；其 Seed Header 至 Scan Header GT 平移中位数 34.17 cm。按 GT 相对运动补偿后的诊断误差回到 9.81 cm/0.1044°，这是使用未来 GT 的误差隔离量，不是可部署预测。Seed trace 不含速度，不能从它做因果运动外推。

## 更新事件及观测模型

FA12-R3 真实闭环使用 `PoseWithCovarianceStamped`。Adapter 要求 frame=`map`、正 Header、有效位姿四元数和有效协方差对角线；消息协方差用于输入有效性/来源记录，不作为观测 R。当前实际模型是 6 维完整 base pose：位置 H 直接观测位置并含 IMU 杆臂姿态耦合项，姿态 H 观测 SO(3) 残差；固定 R 为 xyz 各 0.25 m²、roll/pitch/yaw 各 `(1°)²` rad²，NIS 用 `innovationᵀ(HPHᵀ+R)⁻¹innovation`，在 6 自由度质量门控下更新，位置物理残差门为 5 m、姿态门为 5°。这不同于 FA11 atomic `LidarMatch` 的 matcher-valid/converged/fitness 元数据路径；FA12-R3 的消息适配没有这些原生质量字段。

Map-B NIS P50/P95/max 为 0.0642/0.2768/9.56；798/798 接受并融合。统计是闭环、自身 Seed 反馈、匹配观测经质量选择后的条件 NIS，观测与先验相关且样本跨时间相关；不能直接按独立高斯卡方样本校准，也不能因低 NIS 就调小 R。FA10 的矩阵独立重算只证明 FA10 运行路径的 Kalman 代数正确，不替代 FA12-R3 的逐事件矩阵记录。

在统一 IMU 参考点、同一 frontier Header 比较延迟 LiDAR 处理前后，798 个事件中 `G=||e_before||²−||e_after||²` 为正 667 次（error reduction）、负 131 次（error increase）；合计 +0.682338 m²，中位 +0.000420 m²。更新前后平均平方 XY 误差约 0.010223→0.009368 m²。所有 798 事件的 frontier-before/after Header 相同。该指标量化延迟更新对当时 frontier 的描述性净变化，不等同 scan-time prior/posterior；也不是 798 个独立样本的置信结论。

相邻 LiDAR frontier 间 `D_k=||e_before,k||²−||e_after,k−1||²` 为正 687/797 次、负 110 次，总和 +0.619135 m²。按此定义，正 D 是相邻事件之间 error increase，负 D 才是 improvement。它包含 IMU、Kistler 等更新和延迟历史处理，不能解释为纯 IMU 漂移或归给某一传感器。逐数值验证 `last_after²-first_before² = sum(D)-sum(G)`：两边均为 −0.06320313449 m²，闭合残差 `4.2e-17 m²`。因此总区间净平方误差下降，与 G 的 LiDAR 净改善一致；D 的累计上升抵消了大部分收益。G/D 的横向平方误差净改善 0.542665 m²，但 D 横向累计增加 0.549468 m²；纵向 G/D 分别净改善/增加 0.139673/0.069667 m²。event_trace 无绝对 frontier yaw，不能构造 Yaw G/D。

FA12-R3 的运行参数打开了 `research.export_lidar_matrices`，但已归档的 primary event_trace 只保存创新、R 对角线、NIS、测量和 frontier 位置，不含 H/P/S/K；配置也没有生成 native-shadow `.events.csv`。源码中 `capture_update_matrices` 的 H/P/S/K 持久化位于 shadow event trace，不在普通 event_trace 写入路径。因此真实单臂闭环没有逐事件矩阵、scan-time prior/posterior，也没有完整延迟历史修订快照。该缺口使得本轮无法进一步分离 LiDAR 更新、其他传感器更新及状态注入对 yaw/XY 的边际贡献。

复用 FA11 已有的 785 个 Map-B 固定观测 Scan Header 事件（同一 ESKF 后端，但 atomic `LidarMatch` 路径而非 R3 的 PoseWithCovarianceStamped）可提供有限的航向机制参照：scan-time prior Yaw RMSE 0.0974°，LiDAR posterior 0.0912°，Map-B Match 0.0583°；高速弯分别为 0.1168°、0.1088°、0.0669°。FA11 记录的 scan-time yaw 注入 RMSE 仅 0.00726°（弯道 0.00890°）。这说明该后端在固定观测实验中只有小幅航向修正，且 posterior 仍显著差于 Match；与 R3 FA13-A 旧 yaw-error 插值结果 0.0572°→0.1054°方向一致。R3 本身逐事件 `dyaw` frontier 修正绝对值 P50/P95/max 约 0.0050°/0.0130°/0.0241°。FA11 是固定观测和不同接口，故仅支持“后端航向响应弱”的机制假设，不能证明它解释了 R3 的全部增量。

## Yaw 与传感器证据

同 Header 稀疏状态插值的 NDT Yaw RMSE 0.0572°、ESKF 0.1054°，差 0.0483°；稀疏状态自身 Header 的 ESKF Yaw RMSE 0.1055°。FA13-A2 纠正后，高频 Seed/current 状态自身 Header 的 Yaw RMSE 为 0.1037°，而非 0.192°；后者是错时 GT 比较。NDT Yaw 仍比同刻 ESKF 结果好约 0.048°，但缺少真实 NDT 初值身份和 scan-time posterior，不能把差值归因为 Seed/NDT 或 LiDAR 更新。

用 8,000 个选中 IMU z 陀螺样本与同一物理 Header 上 GT yaw 的 ±5 ms 中心差分比较，gyro-z 与 GT yaw-rate 的相关系数 0.999990；差值均值 −0.0000516 rad/s、RMSE 0.000976 rad/s、绝对 P95 0.00184 rad/s。该数据不支持“明显 Bosch yaw-rate 偏置”作为 0.05° 差值的首要解释。记录的 bgz 均值约 `4.3e-5 rad/s`（约 0.0025°/s），但本次不是独立陀螺偏置标定。

更有数据支持的机制是：NDT 航向观测比滤波输出更接近 GT，而固定姿态 R 为 1° 标准差，远大于该次 Match 的约 0.057° RMSE；FA11 的小 scan-time yaw 注入也支持观测更新权重/可观性不足的假设。滤波还会通过 prior covariance 和位置-姿态交叉协方差综合 IMU/Kistler/LiDAR。R3 归档没有 scan-time prior yaw、posterior yaw、K_yaw、P_cross 和实际后续 yaw 更新贡献，因此不能断言“R 太大”就是原因，也不能把 FA11 的固定观测机制证据直接移植为 R3 闭环因果解释。Euler yaw 评价以同 Header GT 为参照并使用已记录的 Seed 分支消歧；FA12-R3 报告里指出的无序 Euler 分支问题已由评价工具规避，但旋转非交换耦合和稀疏状态时间插值仍限制归因。

## 运行间波动边界

Map-B 的闭环只有一次，Map-A 也只有一次；两者没有可报告的运行间标准差、范围或配对运行差。FA12-R2 的 SIM-1 三次短窗资格实验已观察到跨话题事件次序差异和最大约 4.29 cm 的中间状态位置差；它不是本 80 s Map-B 窗口的性能方差，也不应直接套用为误差条。Map-B 连续状态横向 lag-1 相关 0.995，532 条轨迹点高度相关，不能当成 532 个独立重复。若需要性能验收，必须按仓库要求使用 `PERFORMANCE_VALIDATION`，每臂至少三次独立运行，预注册精度、波动、窗口、覆盖率和判定门；当前单次诊断不能代替。

## 误差来源排序与决策

| 排序 | 证据支持的来源 | 目前可以下的结论 |
|---|---|---|
| 1 | 时间配对和低频状态插值 | `state_trace` 是 6.65 Hz 诊断抽样，高速弯 GT 折线插值本身 lateral RMSE 3.40 cm。它对评价的敏感性已证实，但尚未解释真实 ESKF 轨迹与 Scan-time posterior 的差。 |
| 2 | NDT/Map-B 的路线相关观测误差与后端误差传递 | Match XY RMSE 9.90 cm；位置相关弯道持续偏差仍在，NDT/ESKF 同刻 XY 误差方向相关有限。数据说明两端都有残差，不能把 NDT 全部误差判成地图问题或将差值当更新贡献。 |
| 3 | 延迟 LiDAR 与传播/其他观测的 inter-event 联合作用 | G 净降 XY² 0.6823 m²，D 累计增加 XY² 0.6191 m²；D 包含 IMU、Kistler、其他更新及历史处理，缺少状态版本和逐类快照，无法给 A/C 的因果排序。 |
| 4 | 姿态观测响应 | Yaw 同刻差 0.0504°，FA11 固定观测有较小 scan-time yaw 注入；R3 缺少逐事件 P/K 和 scan-time prior/posterior，姿态 R 响应仍是机制假设。gyro-z 没有显示出可解释该差值的大偏置。 |

对“有多少可由 ESKF 消除”的回答：仍没有因果上限。低频同 Header 重建显示 XY RMSE 差约 0.38 cm，但对插值和诊断状态轨迹敏感；高频 current 约 9.8 cm也不是 scan-time posterior。连续帧不能作为运行样本，一次 DIAGNOSTIC 不能外推重复收益。

下一轮优先做一个隔离良好的 **Map-B 单臂诊断记录补全**：保持算法、Q/P/R、地图和输入不变，给每个 LiDAR Header 记录准确 Seed 身份、scan-time prior/posterior、frontier before/after、H/P/R/S/K、状态注入和完整旋转；并以稀疏高频轨迹/二进制分块写入，检查记录开关前后事件顺序、输出节奏和接受门一致。之后再决定是优化后端姿态/延迟更新，还是回到弯道地图与 NDT 观测质量。暂不改 R/P/Q，不开发联合匹配算法。正式性能结论再按 `PERFORMANCE_VALIDATION` 每臂至少三次独立运行预注册窗口和波动门槛。

## 复算与限制

复算工具：[audit_mapb_residuals.py](../../research/adaptive_ndt_20261210/fa13/audit_mapb_residuals.py)。它输出逐状态、50 m 统计、同 Header Match/ESKF、Seed/Match、frontier G/D CSV、JSON 和空间/配对 RMSE 图。运行例见其参数说明：需要 FA12-R3 归档、SIM-1 GT 和 FA11 `segment_transfer_50m.csv`。

尝试将输出写入统一目录 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa13_mapb_residual_2026-12-17/` 时，系统返回 `Read-only file system`；`findmnt` 确认整块 NTFS 实验盘以 `ro` 挂载。本轮没有重挂载或写到系统盘；计算产物仅暂存于 `/tmp/fa13-mapb-residual/`，本文和可复算代码保存在 Git。故要求的外置 CSV/结构化统计目前无法持久化，待实验盘恢复可写后可用同一命令生成。

没有发现可从现有离线数据证明的生产滤波数学缺陷。当前结论限制为 SIM-1、单次闭环、指定地图/仿真外参及单个 80 s 窗口；Map-B 运行间方差、实际 Fusion Source 接收数、精确 NDT 输入帧数/迭代数/逐扫描耗时、NDT 使用的请求级 Seed ID、完整 K 及延迟修订前后状态均未留档。

## FA13-A2：评价修正与追加离线证据

本节为对 FA13-A 的审计修订，保留上文原始统计作为历史。工具的主要横向/纵向投影现统一使用同一物理 Header 的 GT body yaw；历史“各估计姿态自行投影”的 Match/ESKF 横向 RMSE 为 5.9509/6.5254 cm，GT body 投影为 5.9508/6.5234 cm，差值小，但后者才是可比口径。绝对位置误差始终统一为 `base_link`：ESKF 内部状态是 IMU-origin，使用当前姿态和 `(1.465,-0.172,0.353) m` 杆臂转成 base_link，NDT Match 已是 base_link。状态 yaw 以 SO(3) 四元数提取 yaw 并 wrap 相对 GT yaw；报告 yaw 是平面 yaw 分量，不等同完整三维姿态角误差。

### G/D 收支方向与历史版本

事件按归档 event_id/实际事件记录顺序处理；验证窗有 798 个 LiDAR 事件，事件 Header 单调推进。每个 LiDAR 事件记录的 frontier-before/after Header 完全相同（798/798），因此 G 是同一 frontier Header 上延迟更新前后平方误差之差。event_trace 的 `revised_decisions` 在所有事件均为空；这不是历史状态版本号，也不证明后续事件没有重写较早状态。记录没有轨迹 revision id 或可查询历史快照，因此相邻 D 是归档中相邻 LiDAR 事件时刻记录值的算术比较，不能证明两个端点属于可比的同一历史版本。

| 分量 | G：减少误差（正）/增加误差（负） | `sum(G)` (m²) | D：增加误差（正）/改善误差（负） | `sum(D)` (m²) | 端点平方误差变化 (m²) | 收支闭合残差 (m²) |
|---|---:|---:|---:|---:|---:|---:|
| XY² | 667 / 131 | +0.682338 | 687 / 110 | +0.619135 | −0.0632031 | 4.2e−17 |
| 纵向² | 530 / 268 | +0.139673 | 504 / 293 | +0.069667 | −0.0700066 | 1.4e−17 |
| 横向² | 625 / 173 | +0.542665 | 631 / 166 | +0.549468 | +0.0068034 | −2.0e−16 |

恒等式为 `last_after² - first_before² = sum(D) - sum(G)`；XY 左右均为 −0.06320313449 m²。D 的正总和表示中间环节总体增加了误差，不能写成“后端改善多数时段”或纯 IMU 漂移。D 混合 IMU 传播、Kistler/其他更新、延迟重传播及运行时历史值；缺少每类事件全状态快照，无法进一步归因。event_trace 只存 `dyaw`，没有绝对更新前/后的 yaw，故无法计算 yaw 分量 G/D。

### Seed 消费源码与时间对齐

`eskf_node.cpp` 在选中 IMU Header 上读取 `estimator_->current()`；同时发布 Seed Odometry，并把当前状态及 15×15 P 写入 seed_trace。内部状态存 IMU 原点位置，OutputAdapter 通过姿态与同一杆臂转到 map/base_link；Seed 与正式 Estimate 在该路径上取同一个 `current`，但 seed_trace 不是 ROS 订阅确认或 NDT 请求日志。高频 trace 有 7,642 个样本（95.49 Hz），Header 间隔 P50/P95/max 为 10.002/10.274/20.252 ms。稀疏 state_trace 由 ROS timer 每至少 100 ms 尝试记录当前状态，且仅在物理 Header 前进时写；它有 532 个样本（6.654 Hz），Header 间隔 P50 199.659 ms、最大 200.216 ms。两条轨迹在验证 Scan Header 上都没有精确共同 Header；NDT Header 与 Seed Header 的精确交集也是 0。发布时钟/墙钟和状态物理 Header 不可混用。

NDT 的 `prepareFrameContext()` 使用 `GetNearestPosData()` 从 EKF pose 缓存选择时间上最近的前或后消息，绝对时间差并列时选择后者；随后只做位置/四元数刚体变换，用同一 seed transform 作为 LocalMap 中心和 NDT 初始位姿。配置 `seed_max_age_s=0.12` 只做陈旧拒绝，没有运动外推、历史插值或前次匹配增量。已有 profiling/snapshot capture 源码可记录 NDT 实际 seed stamp/pose，但该 FA12-R3 run 未启用或未归档请求级记录。因此 `seed_trace` 最近前序行绝非已证实的 NDT 初值。

对每个 Scan 取不晚于 Scan、年龄不超过 25 ms 的 Seed（798/798；年龄 P50 9.224 ms、P95 9.545 ms、max 19.569 ms），分别使用 Seed Header GT 和 Scan Header GT：

| 评价 | 样本 | XY RMSE | Yaw RMSE | 说明 |
|---|---:|---:|---:|---|
| Seed vs 自身 Header GT | 798 | 9.81 cm | 0.1044° | 有效的状态误差时间对齐 |
| GT 在 Seed→Scan 间运动 | 798 | 位移中位 34.17 cm，RMSE 35.17 cm | 变化 RMSE 0.126° | 是真实运动，不是 Seed 定位误差 |
| Seed 原样 vs Scan GT | 798 | 38.23 cm | 0.1920° | 旧指标；混合物理时刻，不用于精度结论 |
| 加上 GT 相对运动后的 Seed vs Scan GT | 798 | 9.81 cm | 0.1044° | 未来 GT 诊断补偿，只用于隔离运动贡献 |

seed_trace 没有速度字段，无法做不使用未来 GT 的因果外推。更重要的是，这些都不代表 NDT 真正消费的具体消息。

### 稀疏与高频状态及插值自检

| 轨迹评价口径 | N | XY RMSE | 横向 RMSE | 纵向 RMSE | Yaw RMSE |
|---|---:|---:|---:|---:|---:|
| A. 稀疏 state_trace 自身 Header | 532 | 9.83 cm | 6.92 cm | 6.98 cm | 0.1055° |
| B. 稀疏状态插值至 Match Header | 796 | 9.52 cm | 6.52 cm | 6.94 cm | 0.1076° |
| C. seed_trace current 自身 Header | 7,642 | 9.79 cm | 6.89 cm | 6.95 cm | 0.1037° |
| D. seed_trace current 插值至 Match Header | 798 | 9.83 cm | 6.94 cm | 6.96 cm | 0.1050° |
| E. 轨迹与 Scan 的精确共同 Header | 0 | — | — | — | — |

C/D 是高频 ESKF 内部 current 的误差描述，不是 NDT 初始 Seed 身份或延迟 LiDAR scan-time posterior。C 中 `current` 对应实际 IMU 物理 Header；它可能在后续延迟事件后成为更晚的 frontier，但既有已发布历史不会被回撤重发。D 使用 10 ms trace 线性位置和四元数 SLERP，补出 Scan Header 的内部轨迹。

使用脚本相同插值算子对 GT 自身做测试（先在 state/seed trace Header 采样 GT，再还原 Scan Header，与直接 Scan Header GT 比较）：

| GT 折线采样间距 | XY RMSE | 横向 RMSE | 横向 P95 | 横向最大 | 纵向 RMSE | Yaw RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 稀疏 state Header 到 Scan，间隔 P50/P95 199.95/200.05 ms | 2.16 cm | 1.89 cm | 5.33 cm | 7.39 cm | 1.05 cm | 0.0341° |
| 高频 seed Header 到 Scan，间隔 P50/P95 9.99/20.00 ms | 0.012 cm | 0.0077 cm | 0.0040 cm | 0.102 cm | 0.0092 cm | 0.00035° |

高速弯子集（174 个 Scan）上稀疏 GT 折线横向 RMSE/P95/max 为 3.40/6.00/7.37 cm，直道（473）为 0.46/0.83/3.57 cm。50 m segment 222/223/241/242 的稀疏 GT 折线横向 RMSE 分别为 2.97/3.46/3.55/3.79 cm；高频折线均低于 0.03 cm（segment 242 约 0.024 cm）。这些是 GT 插值自检误差，不是 ESKF 的可减免误差。它们足以影响厘米级前后端差值的解释，但不能把 RMSE 直接相减当修正量。用于同 Header 比较的 GT 仍按真实 Scan Header 插值，未使用稀疏 GT 折线；因此该自检量化的是估计状态轨迹插值可能出现的曲率几何风险，而非对现有指标的数值校正。

### 前后端误差联合分解及空间复查

以 796 个有效 Match Header、同一 base_link 参考点及 GT body frame 评价：XY RMSE NDT/ESKF 为 9.90/9.52 cm，ESKF−NDT 向量差 RMSE 为 10.47 cm；x/y 误差分量相关系数 0.558/0.277。逐点检查 `e_E=e_N+delta` 后，`E||e_E||² = E||e_N||² + E||delta||² + 2E[e_N·delta]` 的数值闭合残差为 `1.7e−21 m²`。这里 `delta` 是两组同刻估计的差，不是已识别的滤波更新注入。横向 NDT/ESKF/delta RMSE 为 5.95/6.52/6.75 cm，相关系数 0.437，有符号均值 +0.08/+2.12 cm；纵向为 7.91/6.94/8.00 cm，相关系数 0.419，有符号均值 −0.71/−2.04 cm；Yaw 为 0.0572/0.1076/0.0953°，相关系数 0.428，有符号均值 +0.0297/+0.0231°。XY 误差向量有 613/796 次反向、183/796 次同向；这与“逐帧绝对误差改善数”不同义。

稀疏轨迹 532 点全局 lateral lag-1 相关为 0.9951，采样间隔中位 199.7 ms；配对 Scan 序列上 795 个相邻对的 NDT/ESKF lateral lag-1 相关为 0.922/0.961，高速直道为 0.954/0.996（466 对），高速弯为 0.889/0.901（168 对）。50 m segment 222/223/241/242 的 NDT/ESKF lag-1 分别为 0.875/0.001、0.864/0.761、0.555/−0.035、0.132/0.451；每段只有 11–17 个相邻对，数值仅作描述，不作独立性或运行方差推断。NDT 与 ESKF lateral error 同刻相关为 0.437，ESKF−NDT lateral delta RMSE 6.75 cm，其 lag-1 相关为 0.900（全窗）/0.820（弯道）；这些量分别表示跨估计关联、空间持续性与两估计差，不是因果分解。FA13-A2 重查 segment 222/223 的稀疏状态 lateral 绝对 P50/P95 为 19.55/21.47 cm、12.83/19.34 cm；但 FA11 的 222 是 high_speed_straight、223 是 high_speed_bend，而 R3 轨迹中的 222/223 分别含 9/12、10/10 个高速弯样本，样本所覆盖的物理状态不同，不能作等价重复对照。FA11 被判定退化的 241/242 在 R3 同为高速弯，R3 绝对 lateral P50 分别 11.22/10.42 cm、有符号均值 +10.54/+9.61 cm；持续偏差复现，但 R3 的 NDT/ESKF 同刻后端净因果仍未分开。

### Yaw 及源码/模型边界

Map-B yaw RMSE 差异修正为 0.0504°，不再用错时 Seed 误差解释；该值因高低频轨迹插值不同而具有记录口径敏感性。FA11 固定观测路径的 yaw 注入与 prior/posterior 仅支持“后端姿态响应可能偏弱”的机制证据；FA12-R3 仍缺失 scan-time yaw prior/posterior、实际 K、位置姿态交叉协方差及请求级 NDT Seed。R3 固定姿态观测 R 为 1°标准差，事件 trace 不含 H/P/S/K，不能仅因 NDT 的 0.057°误差小于 R 就断言 R 过大或调参。

对 8,000 个 IMU `m2`（gyro-z）与同 Header ±5 ms GT yaw-rate 中心差分做线性拟合：相关系数 0.999990；比例斜率 0.99956，截距 −1.67e−5 rad/s；拟合残差 RMSE 0.000970 rad/s，未拟合的均值偏差 −5.16e−5 rad/s。±20 ms、5 ms 间隔的延时网格最佳点在 0 ms，意味着该网格不能显示明显时延。弯道 1,739 点残差均值/RMSE −3.78e−5/0.00133 rad/s，直道 4,773 点 −5.31e−5/0.000598 rad/s。直接积分未去偏的 `gyro_z - GT yaw_rate` 梯形和约 −0.2367°/80 s；先拟合偏置和比例项后的残差积分约 −0.0000225°。因此小残差确实存在，若开环纯积分会累积到超过观测到的 yaw 差距，但这不是实际滤波航向漂移量：ESKF 有 LiDAR/其他更新，且 Euler yaw-rate 与 body gyro-z 在非零 roll/pitch 下不完全相同。高相关不能排除固定偏置；现证据不能将它认定为实际 0.050° yaw 差距的原因。

### 本轮可支持的结论、假设与最小后续记录

数据支持的结论：Seed 对自身 Header 的精度约 9.8 cm/0.104°；Seed 错时 Scan 评价的额外约 33 cm 主要是正常运动；G 净降低当前 frontier XY²，D 正值和正总和是事件间误差增加；稀疏 200 ms 轨迹在弯道的 GT 折线自检误差达到厘米级；相近 NDT/ESKF XY RMSE 不代表误差同源；241/242 的持续 lateral 偏差仍在。尚属假设：姿态观测响应不足参与 yaw 差距、NDT 弯道几何质量构成主要残差源、Kistler/传播产生特定横向退化。当前记录无法判断：请求级 NDT 初值、真正 scan-time posterior、每种传感器对状态的独立贡献、历史状态 revision 版本、Yaw G/D、事件级 H/P/S/K 及运行间波动。

FA13-B 最小补充应只选 Map-B 覆盖 segment 241/242 及 222/223 的闭环窗口，并在请求端记录：Scan Header/序号、精确 seed message Header/pose/收取与选择时间、NDT 实际初值和 map epoch、prior/posterior 完整 SE(3)、对应物理 Header、update 接受原因和实际创新/H/R/S/K/P/注入、frontier revision id 与 before/after 全状态、介入期间 IMU/Kistler event id 和状态快照。高频状态需要带可比较版本号；不需重复记录每帧控制台输出。启动前须复用当前 runner `--preflight-only`，明确该单次诊断不算性能验收。若要估计运行间精度波动，再另行预注册 `PERFORMANCE_VALIDATION`，每臂至少三次运行。

A2 可复算 CSV/JSON 与图表已在 `/tmp/fa13-mapb-a2` 生成；实验卷 `/media/ltc/新加卷` 仍为只读 NTFS，因此外置实验目录无法写入。本轮没有重挂载、启动回放、复制大文件或改生产算法。回归测试位于 `research/adaptive_ndt_20261210/fa13/tests/test_audit_mapb_residuals.py`。

## FA13-B：仿真后端决策与 Loop44 既有包验证

### 执行状态与仿真决策

本轮复核仓库时 HEAD 为 `a900b10`、分支为 `codex/fa8-spatial-bias-limit`，工作树干净。初始普通沙箱里的 `findmnt` 显示 `/media/ltc/新加卷` 为 `ro`；这是错误地把沙箱视图当成宿主机状态。提升权限重新检查后，宿主机挂载为 `ntfs3,rw`，在外置 `experiments` 下创建并立即删除空探测文件成功。当前研究 ESKF 也已通过指定 `/media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace build` 构建和 overlay 验证。本轮仍**没有启动 SIM-1 回放**，实际阻塞是运行链硬资格失败：归档 Fusion/NDT 二进制内嵌 `/autoeagle/...` 配置路径在当前主机不存在；R3 NDT YAML 的 Map-A `pcd_path` 指向系统盘 `/home/ltc/flyagle/data/map_data/yas_north_0911.pcd`，尽管该文件与外置 canonical 数据副本 SHA256 同为 `7d34abe2…`，运行时仍不满足统一数据根要求。不能通过直接使用旧配置或历史 ESKF overlay 绕过该门，也不能修改历史归档配置/地图来伪造通过。

已有 Map-B 归档可以回答精度基线和 A2 评价修正，但不足以执行本轮三个机制对照：

| 计划对照 | 归档缺失的关键输入/状态 | 状态 | 决策含义 |
|---|---|---|---|
| DelayedReplay 到达顺序 vs 物理时间排序 | 无可恢复的同一输入事件集合、完整初始 P/状态版本及逐事件历史快照；`revised_decisions` 为空不等于无历史修订 | NOT_RUN | 不能确认或排除实现偏差；现有 G/D 不是 replay 对照 |
| IMU / Kistler / Wheel / LiDAR 贡献及 0.1–2 s 分支 | event trace 仅保留有限位置、速度增量及观测摘要；不含完整逐事件姿态、bias、P 和可重放输入载荷 | NOT_RUN | D 的增长不能归为传播、Kistler 或 LiDAR 任一项；FA8-R/NM7/NM8 旧结果仍有控制臂/持续性限制 |
| Yaw R = 1°/0.5°/0.2°/0.1°冻结观测对照 | 无逐帧冻结 NDT 全姿态及同一原生事件历史的离线 replay 接口；R3 没有 scan-time prior/posterior 和全量状态输出 | NOT_RUN | 不晋级固定航向 R 候选，也不修改生产默认值 |

源码审计确认当前 ESKF 已有 `research.native_shadow_seed_trace_path` 和 `research.shadow_event_trace_*`。shadow event writer 可以记录两臂的接受决策、innovation、H/R/S/K、P 前后及完整状态；它必须在一个新合格运行中启用。R3 的 `export_lidar_matrices=true` 不能替代该 trace：归档主 event_trace 没有持久化矩阵。NDT 的 seed 选择发生在消费端缓存最近消息（允许前后邻近）并直接形成初值；旧归档没有消费端请求 ID/所选 Header，seed_trace 不足以代替。

据此，本轮仿真结论是**证据不足以改变算法优先级**，而不是证明延迟重传播、IMU/Kistler 或姿态响应没有问题。A2 的 667/798 次 G 改善与 687/797 次 D 增长只描述事件前后平方误差方向，不足以作三个对照的替代。没有观察到可据此归因的生产滤波缺陷；也没有有效的航向 R 收益或副作用数字。按当前证据，不应在仿真侧继续盲目调参；恢复可写实验卷后，最小有决策价值的完整记录应一次同时启用 native shadow 全事件状态矩阵、实际 NDT consumed-seed 元数据及低开销高频状态，随后离线冻结事件做 replay-order、sensor contribution 和 yaw-R 分支。

### Loop44：复用全包工程稳定性结果

主动复核了本机已有 Loop44 `i5_final_cfg_917` 全包报告、结构化汇总和压缩遥测；没有重新播放 70.8 GB 原始 bag。其记录显示：

| 项目 | 已有全包证据 | 适用边界 |
|---|---:|---|
| 连续包时长 | 917.804 s | 从包起点连续播放 |
| IMU 输入 | 275,129 条，接收=处理 | 输入丢弃、队列丢弃、pending retry、时间回退均为 0 |
| LiDAR/NDT 输出 | 18,263，约 19.90 Hz | 20 Hz 输入链路的历史工程运行记录 |
| LiDAR 融合 | 接受 18,226、拒绝 37；延迟 0 | 35 次门控拒绝集中在约 230–242 s，之后恢复；2 次为启动期历史不足 |
| IMU replay 耗时 | P50/P95/max 0.226/0.364/0.710 ms | 是 ESKF 的 Replay 指标，不含 NDT、Deskew 或完整端到端延迟 |
| 队列等待 | P50/P95/max 1.046/1.134/2.121 ms | 未见队列积压趋势；不是全链路延迟 |
| 状态/质量 | 全包只见 UNINITIALIZED→TRACKING；NDT Good 837、Poor 53、Bad/Failed 0 | 生产 I5 工程健康检查，不是当前研究 ESKF 精度验收 |

这份 Loop44 运行使用生产 I5 配置和二进制，报告中的地图 hash 为 `8561cd22…7ad52a`，Deskew 使用 `lidar_deskew_i4`、point time 为 `timestamp`；它不是本仓库研究 overlay 的当前 ESKF 运行，也没有可信独立绝对轨迹真值。NDT 与最近 ESKF 的差异属于一致性量，不是真值误差。实车 fusion v1 静态分支 `+50 ms` Header 偏移已在 FA12-R2 被源码审计，但 I5-Final 实际链使用 Deskew i4；现有 I5 记录不证明该 v1 静态分支被加载或触发。故这一条在 Loop44 的状态为**未确认触发**，不能声称现有实车包已验证或复现。

该复用结果支持旧生产链路在 Loop44 的全包连续性和实时余量，不支持当前研究 ESKF 对生产 EKF 的替代判断。当前研究 ESKF 的 Loop44 全闭环/影子验证仍为 **NOT_RUN**。没有为新研究 ESKF 选择可运行实车配置：唯一现存完整包路径 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3` 不在统一外置数据根；源于旧 `auto-eagle` 工作区的配置、Deskew、NDT、融合二进制及 TF/外参资格也不能移植为当前研究 overlay 证据。实车不应沿用 SIM-1 参数、TF 或外参。独立地图真值、当前 ESKF 的实车初始化/激活、消费端种子、全链路 20 Hz 端到端尾延迟和异常恢复，仍缺合格证据。

### FA13-B 决策表

| 决策项 | 本轮结论 |
|---|---|
| 延迟重传播实现缺陷 | 未验证；现有归档不足以做同流双排序比对 |
| IMU/Kistler 异常误差增长 | 未验证；D 混合多类事件，旧消融存在控制限制 |
| 航向观测权重收益 | 未测试；没有固定观测同流 B0–B3 结果 |
| 前端还是后端优先 | Map-B Match 仍有路线相关共同误差，但因果占比不能分离；没有证据支持改后端参数。暂缓生产改动，优先补齐闭环事件证据与实车当前 ESKF 影子资格 |
| 进入真实车辆影子运行 | **当前不具备**：只有旧生产链的 I5 工程记录，当前研究 overlay 的实车包身份、配置/runtime contract 和影子输出资格未通过验证 |
| 替代生产 EKF | 仍缺当前 ESKF 实车完整闭环、独立真值误差、异常/恢复、长尾实时性、运行间波动及与生产链同输入配对比较 |

本轮完成了离线归档和源码能力审计及 Loop44 既有遥测复核；仿真三个对照和当前研究 ESKF 实车运行均未运行。首个仿真资格阻塞是已归档 Fusion/NDT 二进制引用的 `/autoeagle/...` 配置别名当前不存在，且其 Map-A YAML 仍指向系统盘副本；runner 旧 R3 配置也缺当前版本 `runtime_contract`，不得直接执行。Loop44 原始 bag 目前只核验到 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`，还没有本轮当前 ESKF runtime contract。没有修改滤波器生产参数、地图、外参或输入包，也没有改动 runner。用户指出权限视图后，已完成宿主机可写核验并按唯一 build 入口构建当前 ESKF；本轮提交中的“外置卷只读”结论已在本节开头更正。三个算法对照和新研究 ESKF 实车运行保持 **NOT_RUN**，原因是运行链身份/配置硬门，而非磁盘写权限。

## FA13-C：运行链复核及本轮资格门结果（2026-12-17）

本节更新 FA13-B 对当前运行资格的结论，保留上文历史记录。开始时确认 `a900b10`、`42ab834`、`9f8dc23` 均在分支历史中，分支为 `codex/fa8-spatial-bias-limit`；`AGENTS.md` 的未提交规则增补被原样保留并单独提交为 `d8646a8`。实验盘通过宿主机 `findmnt` 确认 `ntfs3,rw`，在统一实验目录执行空文件创建/删除成功；本轮没有重挂载。提交后使用唯一入口 `eskf-workspace build` 完成增量复用，输出 `ESKF_OVERLAY_OK`，qualified ESKF 安装前缀为 `/media/ltc/新加卷/autoeagle/eskf_build/install/d8646a83ba63fd7ab75c18ff4823ba1a7d828970-63a4f65ffe67854953ddb2078c064b44e292ef493ca602625761af57c875fb30/eskf_localizer`。

Map-A 系统盘副本与统一数据根副本大小均为 642,591,493 bytes，SHA256 完全一致：`7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054`。因此输入身份没有差异，后续配置应指向数据根副本。Map-B 留出地图使用 FA9 全验证归档中的 `mapB_voxel08.pcd`，SHA256 为 `07f39c4c55a47155bf7a2b06cd8fa5b42a5f2b9a5c43d8027506a09ba04f813c`。

旧 R3 runner 已迁移到当前 `runtime_contract` 的新配置位于外置 FA13-C 归档。它固定了已认证 prepared bag SHA、Map-A/Map-B、R3 参数文件、SIM-1 launch、QoS、Fusion/NDT 配置和运行时文件 SHA，并以 `DIAGNOSTIC` 请求 `--preflight-only`。当前 runner 的结果文件明确为 `status: NOT_RUN`、`static_preflight: NOT_RUN`，首个失败为 `SIM-1 requires the compiled lidar_fusion_undistorition_param.yaml path for liblidar_fusion_undistorition.so`。二进制的实际字符串路径是旧 `/autoeagle/SIM-1/staging/...`，主机不存在 `/autoeagle`；归档 NDT 二进制同样嵌入 `/autoeagle/phase_fa12r3.../source_overlay/...`。NDT YAML 的 `pcd_path` 仍指向 `/home/ltc/flyagle/data/map_data/yas_north_0911.pcd`。因此只改 YAML 或增加路径别名都不能满足 runner 对编译路径和实际加载对象的检查。本轮没有启动 ROS、player 或任何回放。

修复 NDT/Fusion 编译身份需要为其源分别生成新研究 overlay；当前指定 `eskf-workspace build` 只选择仓库中的 `eskf_localizer`，并不构建这两个组件。为了遵守“构建只能使用该入口”以及不覆盖历史 `SIM-1`/R3 overlay 的要求，本轮没有用另一个 colcon/CMake 命令或旧目录覆盖历史产物。仿真延迟重传播、传感器贡献、Yaw R 对照仍是 **NOT_RUN**，不是算法 NO-GO。

Loop44 的可复用 I5-Final 结果仍只证明旧生产链路的工程连续性和局部实时性；当前研究 ESKF 的实车闭环未运行。现有实车报告无可信独立绝对真值，也没有一个通过当前 runner runtime contract 的研究 ESKF 实车链。故本轮不能给出当前 ESKF 的实车精度、完整端到端时延、20 Hz 鲁棒性或影子运行资格结论。当前实际 gate 记录及迁移配置在外置目录 `experiments/phase_fa13c_final_diagnostic_2026-12-17/`；失败门记录为 `preflight/map_b_attempt2/qualification.json`。

### FA13-C 决策

| 决策项 | 本轮结果 |
|---|---|
| 实验盘权限 | 宿主机挂载 `rw`，有界写探测通过；先前普通沙箱视图不能代表宿主机状态 |
| 当前 ESKF overlay | canonical build 通过并由 runner 的 `eskf-workspace verify` 机制确认 |
| SIM-1 完整回放 | **NOT_RUN**；当前 static preflight 首门失败于 Fusion 编译期 YAML 路径 |
| NDT 配置/地图 | NDT 库编译期路径过期；YAML Map-A 路径在系统盘；canonical Map-A 哈希一致，Map-B 哈希已固定 |
| 后端 A/B/C 对照 | **NOT_RUN**；缺少合格冻结事件流，不能推断为算法无问题 |
| Loop44 当前研究 ESKF | **NOT_RUN**；没有合格实车 runtime contract 和当前研究栈实际加载证据 |
| 算法候选 | 没有取得新对照收益；不修改生产参数，不晋级后端候选 |

需要的下一项修复是用仓库允许的构建入口产生路径有效的 SIM-1 Fusion/NDT 研究 overlay，并由当前 runner 重新通过完整静态资格；在此之前，不启动长回放或转入实车闭环。

## FA13-C 续：完整诊断运行、离线修正及资格结论（2026-12-17）

本节修正上节“没有启动回放”的当轮状态，并保留它作为当时资格门记录。按用户确认的外置归档继续修复路径：没有建立伪造 `/autoeagle` 别名；Fusion/NDT 的研究 overlay 从归档源码重建到本 FA13-C 外置 `install/`，并确认运行时解析到研究包、加载对应研究库。Map-A canonical 与历史系统盘文件 SHA256 相同，Map-B 使用 FA9 留出地图；runner 旧配置迁移为当前 `runtime_contract`。在 `map_b_attempt13` 静态预检为 PASS 后，`map_b_full_diag_07` 以 `DIAGNOSTIC` 完整播放同一已认证 391.475 s SIM-1 输入至 EOF，ROS stack 初始化、激活为 TRACKING，并实际切换 Map-B epoch 1。运行并非通过资格门：EOF 后 runner 硬性接收数对不上——Kistler measurement 少 12/39,646、Kistler status 少 12/39,640、Wheel 少 7/39,647；Bosch 和 VectorNav 计数相符。故分类是**完整播放、诊断轨迹可分析、runtime qualification NOT_RUN**，没有把它算作性能验收或改动硬门。轨迹完整保存于外置 `experiments/phase_fa13c_final_diagnostic_2026-12-17/runs/map_b_full_diag_07/`。

### 诊断记录校正和结果

离线重算时发现并修复了工具缺陷：事件 `m0..m2` 是 NDT `base_link` 匹配平移，旧诊断函数却把它当成 IMU-origin 状态并再次扣除 `(1.465,-0.172,0.353) m` 杆臂，导致伪造约 1.48 m 的 Match 误差。新计算直接以 base_link 与同 Header GT 比较；全 798 个 Scan 的 NDT XY RMSE/P95/max 为 9.90/18.13/32.20 cm，横向 RMSE/P95/max 为 5.96/12.60/30.33 cm，纵向 RMSE 为 7.90 cm，与 FA12-R3 约 9.90 cm XY 的历史结果相符。事件字段 `m3` 是 `R_base.eulerAngles(2,1,0)[0]` 的单个 Euler 角，不含完整匹配四元数；其分支会与由完整姿态得到的平面 yaw 相差约 π。因此本次事件流不能提供有效 NDT 绝对 Yaw，当前运行的 Match Yaw 指标明确作废/缺失，不以旧错值替代。新增回归测试覆盖 Match 已在 base_link、不重复应用 IMU 杆臂。

主/影子事件计数均为 IMU 8,000、Kistler 8,000、LiDAR 798；影子逐事件保存 NDT Scan Prior/Posterior、H/R/S/K/P 和 frontier 快照。已有基线矩阵复算最大 K 差 `6.66e-16`，扫描后位置重建差 `1.11e-16 m`。同 Header 的 Scan prior→posterior，XY RMSE 9.41→9.06 cm、GT-body 横向 6.49→6.11 cm、Yaw 0.0989→0.0929°；798 次更新中 XY/横向/纵向/Yaw 分别 639/587/503/658 次平方误差改善，XY 净减少 0.5164 m²。高速度弯（174 Scan）横向 RMSE 8.27→7.75 cm，P95 19.01→18.10 cm；这些是本次单次闭环的 scan-time prior/posterior 差，不能外推到运行间性能。

同刻 NDT 与 posterior 的 XY 向量误差 RMSE 是 9.90/9.06 cm，二者误差相关系数 0.241，`ESKF−NDT` delta RMSE 6.00 cm；同 GT-body 横向 RMSE 为 5.96/6.11 cm，相关系数 0.518，delta RMSE 6.00 cm。平方误差分解闭合误差为数值零。约 51% XY 样本的后端 delta 与 NDT 误差向量同向，49% 反向；横向有符号误差同向约 33%、反向约 67%。这些是同刻统计关联，不是 LiDAR 单独因果贡献。当前跑中高速度弯 NDT 横向 RMSE 4.93 cm，posterior 为 7.75 cm；NDT 绝对匹配航向缺失，故不能完整比较 NDT/posterior 姿态，也不能把该位置差独归航向权重。

当前事件 trace 只有 NDT Euler 单角；尚不能得到消费端 Seed ID、完整 NDT 初值姿态或 NDT 迭代/逐帧耗时。该状态是本次运行的新记录限制；Seed 高速 trace 不被冒充成 NDT 消费 seed。Native shadow 是同一输入顺序、同一参数的副本：392 个 checkpoint 的主影子状态相等；它不是物理时间排序参考。事件快照无传播状态转移/完整历史决策 revision 链，因此延迟重传播和 IMU/Kistler/Wheel 的跨事件净变化仍不能独立归因。相同 Header 事件变化中 IMU 364 次的 XY 平方误差差均方根为 `1.16e-5 m²`，Kistler 1,736 次为 `2.76e-5 m²`，LiDAR 798 次为 `1.36e-3 m²`；前两项是事件后 frontier 变化且可能含重播，不是完整贡献或纯 IMU 漂移。

Yaw 权重只完成冻结 prior 的单步矩阵反事实，不能称为 B0–B3 整轨 native shadow 对照：B0 1° 到 B1 0.5°/B2 0.2°/B3 0.1° 的单帧重算使横向 RMSE 6.11→5.95/5.52/5.32 cm，Yaw RMSE 0.0929→0.0852/0.0649/0.0574°；高速弯横向 RMSE 7.75→7.57/7.15/7.05 cm，P95 18.10→17.54/16.40/15.67 cm。B3 相对 B0 的 segment 242 横向 RMSE 却由 8.52 增至 9.92 cm；无单帧 NIS gate 拒绝，但没有状态递推、候选自身 NIS/拒绝决策、bias 长期响应或异常恢复证据。因此固定 R 调整**不晋级**，本结果只将完整 sequential shadow 中的 Yaw 响应列为唯一可优先补齐的后端候选，不是生产参数建议。

### 实车归档核查及最终决策

外置 `eskf_data` 的完整 Loop44 文件盘点未找到原始约 917.8 s Loop44 bag：当前实际 `.db3/.mcap` 文件中有 SIM-0、SIM 回放及片段，但 Loop44 名称下只找到历史 smoke/小包别名、报告、配置和遥测；I5-Final 的 917.804 s/18,263 NDT 输出等结果仍是旧生产栈证据，无独立真值，也不是当前研究 ESKF。不能用这些结果声称研究 ESKF 完成实车验证。故 Loop44 当前研究 ESKF 是 **NOT_RUN**；因目标原始包缺失于统一外置数据根、当前实车 runtime contract/研究版实车 Fusion/Deskew/NDT/外参资格未齐全，本轮未启动实车回放。现有归档仍不证明 Loop44 实际加载实车 fusion v1 静态 `+50 ms` 分支。

| 方向 | 结论 | 证据边界 |
|---|---|---|
| 延迟重传播缺陷 | **未判定；算法修复 NO-GO** | 没有同事件集、同决策语义的物理时间有序 reference，不能把 shadow 同序副本当对照 |
| IMU/Kistler 传播算法修改 | **NO-GO** | 事件后 frontier 统计包含传播/其他更新/重播；未形成来源隔离的误差贡献 |
| 收紧 Yaw R | **NO-GO（参数不晋级）** | 单步矩阵反事实有局部收益和 segment 242 退化，缺完整递推与恢复评估 |
| Map-B/NDT 前端 | **优先级高于已证实后端改动** | 当前 Match 横向 5.96 cm、弯道 4.93 cm；无完整 NDT 姿态/Seed/迭代记录，不能定位具体前端原因 |
| 当前 ESKF Loop44 实车闭环 | **NOT_RUN** | 外置盘未发现完整 Loop44 原始 bag；无当前研究栈实车资格及独立真值 |

本轮值得实施的一项精度方向是完整冻结事件的 Yaw 响应顺序重算（需记录/恢复每个事件的状态转移和候选决策）；现有单步结果只构成优先级信号。前端/地图局部误差仍是当前主要可见的剩余量，但匹配器与后端误差相关、不足以声称所有约 10 cm 误差来自前端。当前不具备生产替代资格，也不具备 Loop44 受控影子运行资格；需要先将完整 Loop44 输入、实车 Fusion/Deskew/NDT/TF 外参链及当前研究 ESKF runtime contract 纳入统一数据根并过硬资格，再评估无真值环境下的稳定性和延迟。外置分析文件包括 `analysis/frozen_capture_summary.json`、`frozen_lidar_event_metrics.csv`、`yaw_weight_frozen_prior_response.csv` 与 `frontier_event_effects.csv`。

### FA13-C SIM-1 收尾补充：运行 08（2026-12-17）

针对运行 07 的输入接收计数缺口，在同一已认证 SIM-1 输入、同一 Map-B 留出窗和冻结算法配置下，以 0.5x rate 进行一次 `DIAGNOSTIC` 恢复回放。运行前重新读取仓库规则并执行 runner `--preflight-only`，静态预检 PASS。运行到 bag EOF，ESKF 初始化和 TRACKING 激活通过；Bosch 39,643/39,643、VectorNav 99,119/99,119、Kistler measurement 39,646/39,646、Kistler status 39,640/39,640、Wheel 39,647/39,647，内部 LiDAR 收到 3,854 次。Map-B epoch 1 首帧 Header 为 `1796629460668958976`，与预注册切换 Header 相同。运行输出在外置 `runs/map_b_full_diag_08/`。

runner 最终 `qualification.json` 仍是 `NOT_RUN`：状态轨迹最后 Header `1796629540660222000` 比注册终点 `1796629540669686016` 早 9.464 ms，精确 `end_ns` 门未通过。异常里的 155.198 ms 是该文件测得的最大相邻间隔，不是本配置设定的失败阈值（配置没有 `max_gap_ns`）。这是完整 EOF 播放但终端状态 Header 覆盖门失败；不把它包装成 runner PASS。state trace 3,133 行、8.86 Hz，seed trace 37,676 行、100.01 Hz。

本次 primary/shadow 事件流各记录 8,000 IMU、8,000 Kistler、796 LiDAR；320,514 次同序比较中状态差异和事件身份差异均为 0。LiDAR 事件有 scan-time prior/posterior 及矩阵；IMU/Kistler 事件有前后状态快照，但没有足以重新驱动 native estimator 的完整原始观测量，也没有完整 revision 链。故这次数据不能建立物理时间排序参考分支、完整传播 replay 或 Yaw-R 顺序 shadow。现有捕获支持机制侧统计，不能回答上述因果问题。

复用 `audit_mapb_residuals.py` 对运行 08 冻结数据离线重算，机器可读结果在 `runs/map_b_full_diag_08/analysis/`：796 对 scan-time 样本的 NDT Match XY/GT-body 横向/纵向 RMSE 为 9.87/5.94/7.89 cm；ESKF scan prior 为 9.43/6.49/6.84 cm、Yaw 0.0988°，posterior 为 9.08/6.10/6.72 cm、Yaw 0.0927°。高速弯 173 帧 Match/ESKF posterior 横向 RMSE 为 4.88/7.72 cm，后端横向 P95 为 18.10 cm。更新前后平方误差净变化分别为 XY 减少 0.519 m²（635 改善、161 恶化）、横向减少 0.390 m²（588/208）、纵向减少 0.128 m²（503/293）、Yaw 减少 0.927 deg²（655/141）。

IMU 同 frontier Header 的 342 个事件 XY 平方误差变化 RMS 为 `1.19e-5 m²`；Kistler 同 Header 的 1,637 个事件为 `2.80e-5 m²`；LiDAR 同 Header 796 个事件为 `1.37e-3 m²`。其他 IMU/Kistler 事件跨物理时间，变化混合状态传播、其他观测和重播。这既不支持当前就修改 IMU/Kistler，也不能当成其累计误差归因。Shadow 仅证明与 primary 同输入顺序的一致性；延迟重传播的排序等价尚未检验。

Yaw 观测标准差 1°、0.5°、0.2°、0.1°的重算仍是对每个 B0 scan prior 独立执行单步更新，不是候选连续轨迹。单步横向 RMSE 为 6.10/5.94/5.51/5.31 cm，Yaw RMSE 为 0.0927/0.0850/0.0648/0.0574°；高速弯横向 P95 为 18.10/17.59/16.48/15.67 cm。但段 242 在 0.1°条件横向 RMSE 由 8.53 升至 9.94 cm。**Yaw-R 调整 NO-GO**；暂不改生产参数。Propagation、延迟重传播和 Yaw 权重三个后端方向均没有通过足以晋级算法的顺序对照。

Loop44 位置已由用户更正并确认：宿主机包位于 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`，大小 70,760,001,536 bytes，旁有 `metadata.yaml`。它未包含在统一 `eskf_data` 清单不等于宿主机没有包。用户要求 SIM-1 完成后暂停，因此本轮未做 Loop44 预检/回放，也未计算 bag 哈希或改动原包。实车当前研究 ESKF 的精度、实时性及资格仍为 **NOT_RUN**。

本轮 SIM 决策：暂不改后端或生产滤波参数，Map-B/NDT 弯道的空间误差仍优先研究；但不能由当前结果断言误差全来自前端，后端和前端误差存在相关性。单次完整播放和单次 runner 末状态边界失败不支持运行间方差或性能验收。下一次实验需记录 NDT 完整初始/匹配姿态和消费 Seed 身份、raw IMU/Kistler/Wheel 测量、完整 delayed-revision 历史，并让终端 Header 覆盖门与实际最后可用输入 Header 采用可验证的一致时间语义。

### Loop44 当前研究 ESKF 尝试（2026-12-17，未进入 bag playback）

用户确认的宿主机原始包位于 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`。宿主机权限复核显示实验卷 `ntfs3,rw`，有界空文件写入探测通过。完整包 SHA256 为 `0be29d090557accc27581007b45660cb5b0063dbcbdd3f3b798e33ff64c1db14`，时长 917.793 s；全包输入审计得到 1,082,535 条选定记录，含 18,355/18,356/18,356 路 LiDAR、183,351 Bosch IMU、229,253 Kistler measurement、91,777 legacy wheel、91,778 VectorNav 三路 IMU/common/attitude 等。Map 0105 外置文件 SHA256 为 `8561cd2254ed35164134a3146e89dfcd403643193ff11c84db93fde2b77ad52a`。

当前 ESKF 由 canonical `eskf-workspace build` 构建并验证；runner 静态预检 `preflight_03/qualification.json` 为 `static_preflight: PASS`，状态 `NOT_RUN` 是 preflight-only 的预期状态。启动 `run_01` 后，runner 在 bag playback 前实际检查进程映射时发现 `libndt_gpu_matcher.so` 同时由 global_init 和 NDT component container 加载。源码依赖确认这是两个合法消费端，旧检查错误地要求所有动态库只能由单一进程映射。已在本地提交 `ae68459` 修正：只有 runtime contract 显式列出共享库消费者时才允许多进程，并且逐个进程仍须匹配准确文件路径、inode、设备号和 SHA256；加入了正反例回归测试（36 tests passed）。

这次启动日志同时暴露另一个必须先修的实车硬门：`global_init` 实际报告 `[MAP] ready path=/home/ltc/flyagle/data/map_data/map_1224.pcd`，而本运行合同要求外置 Map 0105。ESKF 进程映射到本轮研究 overlay，但 global_init 使用的可执行文件 SHA256 为 `208a51be…ee61cb`，其修改时间早于当前源码；当前源码已实现 `config_file` 参数并可读取外置 YAML，旧二进制启动却仍加载编译默认配置。由于实际地图身份不符，runner 在 `/clock`/全传感器播放前终止；`run_01/run_01/player.log` 为 0 字节，输出轨迹仅有表头，不能作为定位或实时性测量。没有把 system `map_1224.pcd` 替代成预注册地图，也没有改写 `auto-eagle`。

因此 Loop44 当前研究 ESKF 的本轮结论仍是 **NOT_RUN**（不是实车算法失败）：实车 bag 身份和静态输入预检通过，live stack 的实际地图硬门失败，完整闭环、20 Hz 端到端时延、异常恢复及精度都未测量。I5-Final 历史 19.90 Hz 与连续性数字只适用于旧生产栈。继续实车回放前必须从当前 `global_init` 源码生成只用于研究的配置可控二进制，并在运行时确认 `[MAP] ready path=` 精确指向外置 Map 0105；随后还需将合法的双消费者路径登记进外部 runtime contract 并重新做当前版本资格检查。受仓库“唯一 build 入口”与“不修改 `auto-eagle`”限制，本轮没有采用另一套 colcon/CMake 命令，也没有擅自创建额外 build/install/log 树。实车影子运行资格仍未取得。

### FA13-C 后续更正：静止段初始化及 Loop44 完整回放（2026-12-18）

本节取代本报告前文“实车运行仍未开始”的当前状态判断，保留此前内容作为 run_01 当时的失败记录。Loop44 包由用户确认位于 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`。run_14/run_15 曾分别在初始化前因 Kistler 接收计数少 1 条停止。按用户确认，仅对 Kistler 预初始化接收数增加 1 条容差；时间新鲜度、Header 年龄、ESKF 原生初始化接受、激活及整包最终接收计数门未放宽。初值从包内 `/localization/pose_with_covariance` 选取，Header `1763205421888543566`，对应静止轮速（wheel vx=0）；用 `ros2 topic pub` 发送至 `/initialpose3d`，没有运行 `global_init`。

修正 runner 对 `topic_pub` 初始化结果解析后，run_17 在 DIAGNOSTIC 模式完成 917.793 s 全包播放至 EOF，播放器返回 0。ESKF 原生接受初值，pose age 0.5 ms，随后激活 ACTIVE。五路输入计数全部匹配：Bosch 183,351、VectorNav 91,778、Kistler measurement 229,253、Kistler status 9,170、wheel twist 91,777；`/clock` 194,344 次、无倒退。运行中状态持续工作，传感器在 bag EOF 后变 stale，最终状态为 DEGRADED。

runner run result 为 PASS、`continuous_playback_complete=true`；顶层 qualification 仍为 NOT_RUN，因为诊断 state trace 5,814 行低于既有 7,000 行覆盖门。最大状态 Header 间隔 210.1 ms。该门未被改写或伪装成 PASS。独立输出适配器 trace 有 402,584 条，Header 平均频率 439.61 Hz、最大间隔 10.12 ms；clock−Header 延迟 p50/p95/p99/max 为 −0.543/2.239/3.664/44.384 ms。这仅是高频输出 topic 吞吐与延迟，不能等同于高频内部状态轨迹、NDT 20 Hz 匹配能力或定位精度。

Loop44 事件 trace 记录 402,585 行，包括 LiDAR 18,278、Kistler 融合事件 182,417、Wheel 融合事件 18,870；这些融合事件数与输入消息接收计数口径不同。LiDAR 事件均接受并融合，事件 NIS p50/p95/p99/max：LiDAR 1.207/7.941/9.942/20.165，Kistler 1.028/6.305/10.455/31.753，Wheel 0.000221/0.00338/0.0611/0.882。主/shadow 同事件序执行 320,514 个 checkpoint 无差异；这只能说明同序执行一致，不是物理时间排序对照。没有独立绝对真值，本次不报告绝对精度，也不把 NDT 或旧生产 EKF 作为真值。没有完成可靠的 NDT 端到端 20 Hz 长尾、异常恢复/连续拒绝、独立精度评价。

SIM-1 Map-B 完整诊断结论沿用 run_08 离线复算：Match XY/GT-body 横向/纵向 RMSE 9.87/5.94/7.89 cm，scan-time ESKF prior→posterior XY 9.43→9.08 cm、横向 6.49→6.10 cm、Yaw 0.0988→0.0927°；高速弯横向 P95 18.10 cm。单次诊断不能给运行间方差。后端候选裁决：延迟重传播没有已复现缺陷，但缺少同事件集物理时间有序参考，不能标为已排除；IMU/Kistler 因果贡献未分离，不支持算法修改；冻结 prior 的 Yaw 降 R 单步反事实总体改善、但 segment 242 退化，未做完整递归 B0–B3，因此不晋级。三个方向均不改生产滤波参数。

最终资格：SIM-1 单次完整诊断已完成，但 runner 终端状态覆盖门未通过，故不是性能验收；Loop44 单次完整实车包播放和当前研究 ESKF 输出已验证，runner 的状态 trace 覆盖门仍 NOT_RUN。实车链当前可进入受控、非生产源的影子工程试运行；正式精度资格和替代生产 EKF 仍不具备，尚缺独立绝对真值、达到预注册覆盖的状态轨迹、异常/恢复验证、NDT/Deskew/后端长尾实时性及独立重复运行波动。

实车机器记录目录：`/media/ltc/新加卷/autoeagle/esk_data/experiments/fa13c_loop44_current_eskf_2026-12-17/run_02/full_replay_17/`（统一目录实际名为 `eskf_data`）；运行结果 `run_01/result.json`，qualification `qualification.json`，配置 SHA256 `f1a408d64e0780cbaefa69c82ab9ae62b868b894c11ffc4bc70a60c21e1d6640`。输入包 SHA256 `0be29d090557accc27581007b45660cb5b0063dbcbdd3f3b798e33ff64c1db14`，Map 0105 SHA256 `8561cd2254ed35164134a3146e89dfcd403643193ff11c84db93fde2b77ad52a`。SIM-1 机器记录位于 `experiments/phase_fa13c_final_diagnostic_2026-12-17/runs/map_b_full_diag_08/analysis/`。

## FA14：实车地图溯源与定位精度证据（2026-12-18）

本节使用用户确认的 Loop32 原始建图包 `/media/ltc/982ADEAF2ADE8A20/大学学习资料/项目/F1/data/loop32_fix_tf_sensors/`，Loop44 `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`，Map 1224/0105，以及 Loop44 run_17 既有全包诊断产物。没有启动新 ROS 回放、没有修改 bag/map/滤波参数。本轮只读复用外置数据；没有把新大型产物写入仓库或系统盘。

### 地图身份和来源

| 对象 | 证据 | 可确认结论 | 边界 |
|---|---|---|---|
| Loop32 | 原始 rosbag metadata：842.702 s、5,075,530 条消息；三路 LiDAR 各 16,853 帧，Bosch IMU 168,419，VectorNav IMU/姿态/INS 约 84.3k，GPS1/GPS2 各 4,213。包内含 `/localization/lio_msg`、`/Odometry`、`/localization/pose_estimator/pose_from_gps` 等约 20–100 Hz 定位记录。 | 用户确认这是 Map 1224 原始建图包；它和 Map 1224 同源。 | 同源 LIO/建图轨迹不能用于独立留出精度验收；定位话题尚无原始地图生成任务 ID/地图 SHA/建图可执行文件 SHA 的关联清单。原始 GPS 仍可能作为独立传感器参考，但须先确认建图初始先验、地图到 ENU 的固定变换、GNSS 测量历元及 fix=8 质量语义。`pose_from_gps` 是由 GPS 原始观测派生，不是第二个独立真值。 |
| Map 1224 | PCD SHA256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`，667,752,070 bytes，55,645,991 points。 | 身份可跨历史配置和地图分析核对；来源包为 Loop32（用户确认）。 | 现存 `fast_lio_pgo` `mapping.launch.py` 只启动 `fastlio_mapping`，`laser_pgo` 节点被注释；`undis.yaml` 输入已 deskew 融合点云和 VectorNav IMU、time offset 0、无 GPS/PGO 参数。这支持“FAST-LIO LIO 建图而未启用该 PGO 节点”的解释，但没有原始建图 commit、实际参数快照、运行日志和原始轨迹到 PCD 的 hash 闭环，故精确算法版本及是否执行过其它离线优化仍未证实。未找到与该 PCD 身份闭合的 `optimized_poses.txt`/原始建图轨迹归档。 |
| Map 0105 | `map_0105_voxel_fix.pcd` SHA256 `8561cd2254ed35164134a3146e89dfcd403643193ff11c84db93fde2b77ad52a`，1,076,921,104 bytes，67,307,313 points。 | 与 Map 1224 是不同文件/点集。历史同区几何审计在相同 XY 区域观察到约 +28.49 m 的 1224 原生 Z datum 差；补偿后局部点云可重合。 | 不足以证明 0105 由 1224 派生、重新建图或裁剪而来。其建图包/算法/PGO/GNSS 约束的完整来源未找到，也不能确认 Loop44 是否参与 0105 建图。 |

Loop32 FAST-LIO 配置能解释 Map 1224 的可能建图链，但不是实际建图运行记录。Map 0105 的完整来源仍不清楚。历史地图比较还发现 1224 在 0105 帐篷结构缺失处有较高 NDT fitness；这支持局部地图几何是一个候选误差来源，不证明它解释当前 Loop44 的误差。

### Loop44 独立参考资格与当前 ESKF 的 GNSS 相对结果

Loop44 VectorNav GPS1 有 4,589 个约 5 Hz 记录，其中项目自定义 `fix=8` 为 4,227。按 `fix=8`、卫星数 ≥12、水平 PosU ≤0.5 m、垂直 PosU ≤1 m、VelU ≤1 m/s 预先筛选，得到 4,217 点，覆盖 833.9 s，最长连续段 223.8 s。PosU 在驱动中按 N/E/D 标准差（m）读取；但 `fix=8` 并非当前消息定义的标准枚举，厂商/项目映射及实际精度没有独立确认。GPS Header 是 ROS 接收时间，不是已经校准的测量历元。100 Hz VectorNav INS/RTS 轨迹复用同一 GNSS，并且历史 `Common` 姿态到 `base_link` 的杆臂旋转已被证明错约 63°；原始 GPS、派生 RTS 和包内生产 EKF 均不能单独充当独立真值。当前 run_17 初始化位姿亦来自包内定位输出，存在初始信息相关性。

离线计算直接读取 run_17 `seed_trace.csv` 的 91,141 个高频内部状态及原始 GPS1 NPZ；将 IMU-origin 状态按 `imu_bosch=[1.465,0.172,0.0403] m` 转为 `base_link`，再用配置 `vectornav_ant1=[3.247,0,0.583] m` 转到 GPS 天线点。ENU 原点固定为当前 Loop44 ESKF 配置 `(24.4710399°,54.605548°,0 m)`，没有拟合平移/旋转。对状态 Header 做线性插值，最大间隔 50 ms；GPS 配对完全使用真实 Header，不用 CSV 行号。以下是相对 GNSS 的条件性结果，不是认证的绝对定位精度：

| 评价口径 | 样本 | ESKF XY RMSE / P50 / P95 / P99 / max (m) | 历史生产 EKF XY RMSE / P50 / P95 / P99 / max (m) |
|---|---:|---:|---:|
| GPS Header + 0 ms | ESKF 4,217；生产 4,211 | 2.448 / 1.967 / 4.250 / 4.914 / 6.239 | 2.752 / 2.273 / 4.824 / 5.480 / 6.788 |
| GPS Header −75 ms（沿用历史关联假设，未经校准） | ESKF 4,217；生产 4,211 | 0.583 / 0.515 / 1.030 / 1.210 / 1.474 | 0.510 / 0.429 / 0.808 / 1.181 / 2.175 |

时间假设改变时方案排序翻转：0 ms 下 ESKF 看起来更贴近原始 GPS，−75 ms 下历史生产 EKF 更贴近。−75 ms 不是本轮标定值，也不是合法的真值历元修正；该敏感性证明时序尚未闭合，因此不能宣称 ESKF 精度优于/劣于生产 EKF。按固定 −75 ms 条件并用 GPS 5 Hz 位移速度分层，ESKF 天线点 GNSS 残差 XY RMSE：GPS 速度 <2 m/s 为 0.630 m（969 点），2–10 m/s 为 0.317 m（501 点），≥10 m/s 为 0.603 m（2,747 点）；这些分组沿用同一未标定时移，不是高速绝对误差。

相对位移误差使用同一固定时移、两个端点的 GPS 原始位移作比较：

| 间隔 | 有效对 | ESKF−GPS 位移差 RMSE，0 ms / −75 ms (m) |
|---:|---:|---:|
| 0.1 s | 不可用 | GPS 仅约 5 Hz，不能解析 0.1 s 相对运动 |
| 0.5 s | 不足以按 ±30 ms 物理间隔配对 | 5 Hz 采样相位使最近间隔落在约 0.4/0.6 s；不冒充 0.5 s 指标 |
| 1 s | 4,008 | 0.686 / 0.316 |
| 2 s | 3,974 | 1.179 / 0.308 |
| 5 s | 3,895 | 2.232 / 0.482 |
| 10 s | 3,889 | 3.115 / 0.589 |

上述 RPE 同样是 GPS 接收时间与固定移位 ESKF 轨迹的相对位移差。时移对长间隔结果仍有明显影响，不能据此声称真实漂移达到某个数值。Loop44 没有独立测量航向；Map 0105 的 NDT Match Event 只持久化位置及一个会受 Euler 分支影响的单角 `m3`，没有完整 NDT 四元数，所以本轮无法给 NDT 绝对 yaw 或用其 `m3` 正确恢复天线参考点，也不能报告 NDT 绝对位置精度。

### 后端与前端的一致性、生产 EKF 对照

run_17 内部高频状态自身 Header 均值频率为 99.81 Hz；这利用 FA13-C `seed_trace`，不把 runner 5,814 行 `state_trace` 覆盖门改判为通过。与历史 Loop44 GPS-OFF 生产 EKF 的 91,031 个共同物理状态时刻配对，base_link XY 分离 RMSE/P50/P95/P99/max 为 0.410/0.267/0.817/1.033/1.424 m，ENU 有符号均值差为 `(0.001,0.021) m`。Yaw 绝对差 P50/P95/P99 为 0.170°/1.665°/2.666°，另有 8/91,031 点超过 90°，最大 176.35°；这是两套轨迹差异，不是 yaw 真值误差，极端点也需在取得独立航向后复核。

在每个 NDT Scan Header 直接将约 99.8 Hz 内部状态插值到同一时刻，并在相同 `base_link` 参考点比较，18,278 对的 ESKF−NDT 平面位置分离 RMSE/P50/P95/P99/max 为 0.721/0.423/1.406/1.580/1.758 m。它说明闭环后端并非逐帧等同于 Match，但不能判定哪一方更准或把差异分解为传播/更新贡献。当前运行没有保存 scan-time prior 的完整输出、NDT Seed 消费身份/全姿态或独立轨迹真值，无法用此差值归因 NDT 与 ESKF 的精度责任。

### FA14 决策

| 问题 | 结论 |
|---|---|
| Loop32/Loop44 是否有独立绝对真值？ | **目前没有合格真值。** Loop44 fix=8 GPS 可作条件性相对参考；来源质量、有效历元和坐标/参考点尚未独立校准。Loop32 LIO轨迹与 Map 1224 同源，不能当独立留出真值；Loop32 原始 GPS 可能独立于 LIO，但建图先验、地图 ENU 变换及测量历元未闭环。Loop44 100 Hz RTS 姿态杆臂链不合格。 |
| Map 1224 与 Map 0105 的关系？ | 1224 来自 Loop32（用户确认）；可用配置支持 FAST-LIO LIO 而 PGO 节点未启动，但实际生成版本未闭环。0105 来源未知。文件/点集不同、XY 区域有重合、1224 的原生 Z 比 0105 高约 28.49 m；无证据证明 0105 是 1224 派生或 Loop44 未参与其建图。 |
| 当前 ESKF/NDT 实车精度？ | **绝对 XY、Yaw 精度均不能确认。** 当前 ESKF 在固定 −75 ms 条件下对 GPS1 的 XY 相对 RMSE 为 0.583 m，0 ms 则为 2.448 m。NDT 只可报告与 ESKF 的同刻位置分离 0.721 m，不能报告 NDT 绝对精度。 |
| ESKF 相对生产 EKF？ | GNSS 相对排序随未标定时间假设翻转；共同轨迹 XY 差 RMSE 为 0.410 m。没有证据证明 ESKF 精度胜出。 |
| 主要误差来自地图、前端还是后端？ | Loop44 现有数据无法因果区分。历史地图差异和 Map 1224 局部缺失结构支持地图/NDT 为可检验候选；当前差值并不能排除后端。 |
| 是否进入车辆工程影子运行？ | **可进入只记录、不控制、不切换定位源的受控工程影子阶段**：已有真实 Loop44 全包连续闭环运行。此建议仅是工程日志验证入口，不是精度资格；高频输出吞吐不是 NDT 实时性证明。 |
| 是否继续改定位算法/替代生产 EKF？ | **暂不晋级算法改动，也不替代生产源。** 先闭合独立 GNSS/INS 或测绘真值、接收 Header 到测量历元、base_link/天线/姿态完整外参，并为 Map 0105 建立来源清单。 |

本轮没有确认研究评价代码错误，没有因此新增代码或测试。Loop32 完整闭环回放未运行：Loop32 LIO/建图轨迹与 Map 1224 同源，不能作为独立留出精度证据；单独重放也不会解决原始 GPS 的 fix=8 语义、测量历元和地图到 ENU 固定变换尚未确认的问题。原始 GPS 仍可能成为独立传感器参考，待来源/坐标/时序闭合后再决定是否需要当前 ESKF 回放。Loop44 现有完整运行的内部状态轨迹足以做上述离线相对分析。没有把资格门放宽，也没有把 DIAGNOSTIC 运行为正式精度验收。

## FA16 实车跨包评价与纵向差异

车辆 URDF 历史依据为用户提供的 a2rl_race.urdf.xacro Git 记录。56825f8（2025-10-06）用质心作 base_link，前轴 x=1.606 m。a8d0acd（11-03）改为后轴地面投影，前轴 x=3.115 m，原点迁移 1.509 m。dc8bba2（12-05）记录天线相对 VectorNav 为 (1.570,0,-0.527) m，VectorNav 绕 X 旋转 π，距前轴 (-1.438,0,0.056) m。假设 10、11 月天线安装同 12 月，Loop32 用 (1.738,0,0.583) m，Loop44 用 (3.247,0,0.583) m。两者 Bosch x 分别为 −0.044 和 1.465 m。两包雷达前、左、右 pitch 为 −1.550、−1.553、−1.542 rad，后期配置为 −1.556、−1.563、−1.565。Map 1224 同源于 Loop32，建图当时实际生效版本未由日志确认。

本轮启动时误用原 run_17 的转义 YAML 路径，ESKF 打开时截断原 event_trace、state_trace、seed_trace 三个 CSV，现存仅表头。未发现备份。原 result、output_trace、日志和 FA14 已发表统计保留，output_trace 只存时间。无法重建该次 Map 0105 同 GPS 样本配对。后续正式进程使用独立路径。

Loop32 复用 manual_03/gps_lever_sensitivity.csv，固定 +215.8 至 +765.8 秒，GPS1 Header −75 ms。2,750 个原始历元中 G0/G1 分别 2,718/2,684，覆盖 542.16/535.16 s。纵向取车头正向，横向左正。直接比较用 NDT 原始事件 Header、m0/m1 的 base_link 平移及去除 Bosch 杆臂的 current，50 ms 内插值，按 current 航向投影。frontier 前后缺独立完整姿态，用同一时刻高频姿态扣除杆臂、120 ms 内插 NDT 作参考，仅评价相对变化。两次更新间含传播和其他更新。没有完整 scan-time prior/posterior。

Loop32 10,996 对同 Scan 纵向差均值 −8.66 cm，横向 −0.60 cm。Kistler vx 与纵向差相关 −0.448，速度导数、yaw rate、frontier age、Seed age 分别为 0.003、0.175、0.077、−0.042。模型截距 +1.02 cm，斜率 −10.60 ms。按时序切五块，训练排除留出块和两端 1 s，留出 RMSE 均值 8.22 cm，训练均值基线 9.21 cm。不能由此确定实际时钟延迟。LiDAR 同 frontier 相对 NDT 纵向均值 −8.76→−8.63 cm，单步向前 1.24 mm，更新间平均 −1.24 mm。平稳直道（速度 >5 m/s，|yaw rate|<0.04 rad/s，|加速度|<0.5 m/s²）1,548 点 Kistler vx 减 GPS 水平速率均值 −0.031 m/s，相对差均值 −0.30%。两者仍存在天线与光学传感器位置、侧滑、坡度和时间口径差别。按 50 ms 积累约 −1.54 mm，量级支持速度观测与 LiDAR 周期修正平衡假设，尚需独立速度和同事件消融验证。

两包首条生产 Odometry child_frame_id 均为 base_link，父系分别 global_ekf、map。历史程序精确版本、地图、时钟与传感器融合策略均有混杂，排名限于包内轨迹工程比较。GPS XY 使用原始历元、全姿态杆臂、共同 VectorNav 航向及相同坐标基准。数据文件 analysis.json 含各分量均值、标准差、RMSE、绝对 P50/P95/P99/max、速度与 30 s 分块。grid.csv 使用 50 m ENU 网格统计前后端分离。GPS 定义使用 G0 与相邻连续 G1，速度组 <10、10–25、≥25 m/s，快弯 |yaw rate|≥0.1，快直 <0.04，制动/加速阈值 ±2 m/s²。


### FA16 续接结果：Loop44 + Map 1224

**DIAGNOSTIC_ONLY：整包末端覆盖已核实，未重新播放；绝对精度、地图单因果比较与生产替换均未验收。** 续接时播放器已退出，REPLAY 九宫格仍存在。使用原包 SQLite 记录时长 917.804 s；最后状态 Header 离最后记录约 2.52 ms（既有评价用选定事件终点，差 2.11 ms）。独立 FA16 目录保留独立 YAML、TF、窗口、启动命令、日志及原始输出。轨迹：91,143 个单调且唯一的高频状态（99.524 Hz，物理间隔 P95 14.82 ms、max 63.97 ms）；18,276 个 NDT Match（19.995 Hz，P95 50.70 ms、max 150.00 ms），MCAP Header 集与逐帧 profile 完全一致；18,276 次 LiDAR 事件均接受，但不等同于无丢帧或全收敛：profile 累计队列丢帧 2、记录器丢条 0、40 个 Match 报非收敛/未成功而仍输出，其中预选圈 8 个。此处 NDT 工程比较使用实际发布轨迹，不把这些帧隐式删掉。NDT 匹配 P50/P95/P99/max 为 2.74/5.54/8.37/15.25 ms。日志记录 Wheel 激活后 Kistler 主用、末端输入结束后转 DEGRADED；250 Hz IMU 探针不是 ESKF 发布频率。运行记录没有严格重放输入计数对账，也没有完整 scan-time prior/posterior。

Loop44 原包静态 TF 含前轴 3.115 m、前轴→VectorNav x=−1.438 m、旋转绕 X π，不含独立的 GPS1 天线边。用历史安装量 (1.570,0,−0.527) m 合成 (3.247,0,0.583) m，**是明确的工程假设，不是 Loop44 独立标定**。三套轨迹以 base_link 对固定 −75 ms 的 GPS1 工程参考；原包生产 Pose 父系与 NDT Match 均为 map，生产 Odometry child 为 base_link。未用残差拟合时移或坐标对齐。run_17 的三个轨迹 CSV 已截断，只余表头；时间记录、日志和 FA14 汇总仍在，未找到该次可用于配对的位姿副本。Map 0105 **无法同历元配对**，历史 0.583 m 采用不同窗口且不能并入本表。Loop32 manual_03 的高频状态、NDT profile、事件和 GPS 配对数据仍在。

既有 FA16 评价忽略 manifest 的 selected_ids，把所有 usable 圈当主口径。已修复：预选 0–2 圈为主，8 个完整圈单列敏感性，原有结果未覆盖。预选 206.709 s / 1,033 原始历元：G0 909/178.78 s（86.5% 时间），G1 877/172.43 s（83.4%），各档三方法全部同历元配对。8 圈共 540.434 s，G0 2,398/471.40 s（87.2%），G1 2,285/448.47 s（83.0%）。Loop32 固定区间 G0/G1 2,718/2,684（542.16/535.16 s），下列是采用 1.738 m 杆臂的已有数据重读，不是新回放。

| G1 同历元样本 | ESKF XY RMSE | NDT XY RMSE | 包内生产 EKF XY RMSE |
| --- | ---: | ---: | ---: |
| Loop32 同源建图包，2,684 | 0.177 m | 0.148 m | 0.797 m |
| Loop44 跨包预选三圈，877 | 0.572 m | 1.137 m | 1.486 m |
| Loop44 跨包八圈敏感性，2,285 | 0.913 m | 1.283 m | 1.987 m |

跨包 ESKF 主口径相差 +0.395 m，但速度、地图同源性、车辆版本、GPS/圈段覆盖均变了，不是地图退化量。预选三圈高速样本 724 点，高速弯 324 点，高速直道 312 点；Loop32 ≥25 m/s 为空。预选三圈 ESKF/NDT/生产 EKF 横向 RMSE 0.231/0.145/0.488 m，纵向 RMSE 0.523/1.128/1.404 m，纵向有符号均值 +0.390/+1.013/−1.164 m。ESKF 的 XY 改善来自纵向，横向不比 NDT 小；第 4 圈（从 0 编号）八圈报告的 ESKF/NDT G1 XY RMSE 均约 2.08 m，不能用预选三圈掩盖。完整 P50/P95/P99/max、均值/标准差、速度、直弯、制动/加速和逐圈结果见重新计算 JSON；50 m 地图格及图提供空间重复偏差线索。

同 Scan Header 的 ESKF−NDT 纵差不依赖 GPS 固定偏移。Loop32 平均 −8.66 cm（10,996 对），Loop44 预选平均 −65.72 cm（4,040 对），八圈 −78.26 cm（10,710 对）。复现方向，不复现幅值。预选与速度、加速度、yaw-rate 的边际相关分别 −0.870/−0.165/+0.556，有效速度斜率 −22.87 ms；八圈 −25.58 ms。预选留一圈、同一可比空间格下，固定均值/50 m 空间格/速度/速度+加速度+yaw-rate RMSE 均值 0.409/0.233/0.209/0.199 m；八圈 0.431/0.194/0.200/0.189 m。固定常数不足，但空间和工况高度混杂；速度项不是实测延迟。预选同 frontier 的 LiDAR 纵向前修正代理 +10.46 mm；仅比较相邻且间隔不超过 75 ms，同圈内更新之间平均 −10.67 mm，八圈 +12.32/−12.37 mm。该间隔量含其他事件和 NDT 参考变化。八圈 59 个稳态直道 GPS 对中，Kistler vx 减 GPS 水平速率平均 −0.336 m/s，乘 50 ms 约 −16.8 mm；量级可解释部分间隔差，但天线/光学测点、历元、姿态与速度质量未独立对齐，不能归因给 Kistler 或滤波器一项。

**决策：** GPS 参考下可报告诊断误差，不能报告绝对精度或独立 Yaw 真值。跨包结果支持只记录、不控制、不切定位源的工程影子运行；不支持改生产 Q/P/R 或替换生产 EKF。要做因果分解，应固定事件与前端输出，记录同扫描 prior/posterior、重传播事件顺序和独立车辆速度基准；要做生产资格，应补独立时间与外参标定、测量真值、严格同历元地图/算法配对及跨速度/退化工况重复验证。

外置归档：`eskf_data/experiments/fa16_loop44_1224/`，续接分析在 `final_audit_v1/`，原始采集保留在父目录。运行代码身份为启动脚本指定的研究 overlay `452e5ec`，不是分析提交；地图绑定 `maps/map_1224_loop32.pcd`。归档校验覆盖三种轨迹、录制 MCAP、NDT profiling、配置、日志、输入派生 GPS 及分析产物；原包及地图未改动。评价代码为 `fa15/evaluate_loop32.py` 与 `fa15/fa16_spatial_readout.py`。
