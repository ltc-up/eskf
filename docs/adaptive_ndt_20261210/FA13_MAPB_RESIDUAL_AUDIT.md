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

以真实 Match Header 为目标，在相邻记录状态 Header 间插值（796/798，覆盖 99.75%；括点宽度 P50/P95/max 199.95/200.05/200.22 ms）后，前端 Match 与 ESKF 状态的 XY RMSE 分别为 9.90/9.52 cm，横向 RMSE 为 5.95/6.53 cm，纵向 RMSE 为 7.91/6.94 cm，Yaw RMSE 为 0.0572/0.1054°。配对逐帧 XY 绝对误差改善中位为 −0.42 cm；376 帧改善、420 帧恶化。该结果表示全局 XY RMSE 的前后端净差仅约 3.8 mm，而横向 RMSE 与 Yaw 在此配对下变差；它不是 Kalman 增益。稀疏状态插值存在约 200 ms 支撑间隔，尤其转弯段应视为更好的同刻描述而非真实 10 Hz 状态快照。

在配对高速弯子集（174 个 Match Header）中，Match/ESKF 插值 XY RMSE 为 8.07/9.65 cm，横向绝对 P95 为 11.42/16.91 cm，Yaw RMSE 为 0.0694/0.1274°。原始 532 状态统计的弯道横向 P95 是 19.88 cm；样本口径不同，不能互换。

对每个 Match Header 取不晚于该 Header、最多早 25 ms 的 Seed（798/798 覆盖；年龄中位 9.22 ms、P95 9.55 ms、最大 19.57 ms），Seed XY RMSE 为 38.23 cm，Match 为 9.90 cm；Seed Yaw RMSE 为 0.192°，Match 为 0.0572°。这是强烈的“运动先验误差被 NDT 拉回”的诊断信号，但 Seed trace 没有 NDT 请求级 Seed ID，故是因果最近状态而不是已证明的实际订阅样本身份。ESKF 结果回到约 9.5–9.8 cm，说明前端大幅纠正并没有表现为更低的全局 RMSE；已有资料不能判断这是 scan-time 更新增益不足、后续传播/速度更新改变、延迟重传播历史修订还是稀疏状态插值造成。

## 更新事件及观测模型

FA12-R3 真实闭环使用 `PoseWithCovarianceStamped`。Adapter 要求 frame=`map`、正 Header、有效位姿四元数和有效协方差对角线；消息协方差用于输入有效性/来源记录，不作为观测 R。当前实际模型是 6 维完整 base pose：位置 H 直接观测位置并含 IMU 杆臂姿态耦合项，姿态 H 观测 SO(3) 残差；固定 R 为 xyz 各 0.25 m²、roll/pitch/yaw 各 `(1°)²` rad²，NIS 用 `innovationᵀ(HPHᵀ+R)⁻¹innovation`，在 6 自由度质量门控下更新，位置物理残差门为 5 m、姿态门为 5°。这不同于 FA11 atomic `LidarMatch` 的 matcher-valid/converged/fitness 元数据路径；FA12-R3 的消息适配没有这些原生质量字段。

Map-B NIS P50/P95/max 为 0.0642/0.2768/9.56；798/798 接受并融合。统计是闭环、自身 Seed 反馈、匹配观测经质量选择后的条件 NIS，观测与先验相关且样本跨时间相关；不能直接按独立高斯卡方样本校准，也不能因低 NIS 就调小 R。FA10 的矩阵独立重算只证明 FA10 运行路径的 Kalman 代数正确，不替代 FA12-R3 的逐事件矩阵记录。

在统一 IMU 参考点、同一 frontier 时间比较延迟 LiDAR 处理前后，798 个事件中 `G=||e_before||²−||e_after||²` 为正 667 次、负 131 次；合计 +0.682 m²，中位 +0.000420 m²。更新前后平均平方 XY 误差约 0.01022→0.00937 m²。它量化了该次运行中 LiDAR 延迟更新对当时 frontier 的净表现，但不等同 scan-time prior/posterior；也不是 798 个独立样本的置信结论。

相邻 LiDAR frontier 间 `D=||e_prior,k||²−||e_posterior,k−1||²` 为正 687/797 次，负 110 次，总和 +0.619 m²。D 包含 IMU 传播及 Kistler 等其他更新，不能归给某一来源。两种 G/D 仍显示后端会改善多数时段，但横向和 Yaw 尾部仍有明显局部回退。

FA12-R3 的运行参数打开了 `research.export_lidar_matrices`，但已归档的 primary event_trace 只保存创新、R 对角线、NIS、测量和 frontier 位置，不含 H/P/S/K；配置也没有生成 native-shadow `.events.csv`。源码中 `capture_update_matrices` 的 H/P/S/K 持久化位于 shadow event trace，不在普通 event_trace 写入路径。因此真实单臂闭环没有逐事件矩阵、scan-time prior/posterior，也没有完整延迟历史修订快照。该缺口使得本轮无法进一步分离 LiDAR 更新、其他传感器更新及状态注入对 yaw/XY 的边际贡献。

复用 FA11 已有的 785 个 Map-B 固定观测 Scan Header 事件（同一 ESKF 后端，但 atomic `LidarMatch` 路径而非 R3 的 PoseWithCovarianceStamped）可提供有限的航向机制参照：scan-time prior Yaw RMSE 0.0974°，LiDAR posterior 0.0912°，Map-B Match 0.0583°；高速弯分别为 0.1168°、0.1088°、0.0669°。FA11 记录的 scan-time yaw 注入 RMSE 仅 0.00726°（弯道 0.00890°）。这说明该后端在固定观测实验中只有小幅航向修正，且 posterior 仍显著差于 Match；与 R3 同 Header 0.0572°→0.1054° 的差距方向一致。R3 本身逐事件 `dyaw` frontier 修正绝对值 P50/P95/max 约 0.0050°/0.0130°/0.0241°。FA11 是固定观测和不同接口，故仅支持“后端航向响应弱”的机制假设，不能证明它解释了 R3 的全部增量。

## Yaw 与传感器证据

同 Header 插值的 NDT Yaw RMSE 0.0572°、ESKF 0.1054°，差 0.0483°；在原始稀疏状态统计中 ESKF Yaw RMSE 0.1055°。而高频 Seed 的 Yaw RMSE 约 0.192°，说明 NDT Match 与 ESKF 都相对 Seed 有改善，但 ESKF 没有达到 Match 的误差水平。

用 8,000 个选中 IMU z 陀螺样本与同一物理 Header 上 GT yaw 的 ±5 ms 中心差分比较，gyro-z 与 GT yaw-rate 的相关系数 0.999990；差值均值 −0.0000516 rad/s、RMSE 0.000976 rad/s、绝对 P95 0.00184 rad/s。该数据不支持“明显 Bosch yaw-rate 偏置”作为 0.05° 差值的首要解释。记录的 bgz 均值约 `4.3e-5 rad/s`（约 0.0025°/s），但本次不是独立陀螺偏置标定。

更有数据支持的机制是：NDT 航向观测比滤波输出更接近 GT，而固定姿态 R 为 1° 标准差，远大于该次 Match 的约 0.057° RMSE；FA11 的小 scan-time yaw 注入也支持观测更新权重/可观性不足的假设。滤波还会通过 prior covariance 和位置-姿态交叉协方差综合 IMU/Kistler/LiDAR。R3 归档没有 scan-time prior yaw、posterior yaw、K_yaw、P_cross 和实际后续 yaw 更新贡献，因此不能断言“R 太大”就是原因，也不能把 FA11 的固定观测机制证据直接移植为 R3 闭环因果解释。Euler yaw 评价以同 Header GT 为参照并使用已记录的 Seed 分支消歧；FA12-R3 报告里指出的无序 Euler 分支问题已由评价工具规避，但旋转非交换耦合和稀疏状态时间插值仍限制归因。

## 运行间波动边界

Map-B 的闭环只有一次，Map-A 也只有一次；两者没有可报告的运行间标准差、范围或配对运行差。FA12-R2 的 SIM-1 三次短窗资格实验已观察到跨话题事件次序差异和最大约 4.29 cm 的中间状态位置差；它不是本 80 s Map-B 窗口的性能方差，也不应直接套用为误差条。Map-B 连续状态横向 lag-1 相关 0.995，532 条轨迹点高度相关，不能当成 532 个独立重复。若需要性能验收，必须按仓库要求使用 `PERFORMANCE_VALIDATION`，每臂至少三次独立运行，预注册精度、波动、窗口、覆盖率和判定门；当前单次诊断不能代替。

## 误差来源排序与决策

| 排序 | 证据支持的来源 | 目前可以下的结论 |
|---|---|---|
| 1 | 地图/匹配及路线位置相关误差 | Map-B Match 本身 XY RMSE 约 9.9 cm；弯道 segment 222/223 及重复出现的 241/242 有持续横向偏差。地图不是独立真值，故不能把全部前端残差定性为地图错误。 |
| 2 | 后端在横向尾部与姿态上的传递不足 | 同刻配对中 ESKF XY RMSE 仅比 Match 低约 3.8 mm，横向 RMSE +0.58 cm、Yaw RMSE +0.048°；多数事件 frontier G 为正但仍有约 16% G<0。证据支持后端响应存在改进余地，但没有单独因果量。 |
| 3 | 传播、Kistler 速度更新及延迟闭环相互作用 | Seed 到 Match 的误差大幅下降、相邻 LiDAR D 混合了约 100 ms IMU/Kistler 历史；但当前数据无法拆开各自贡献。Bosch yaw-rate 的 GT 一致性较高，不支持大偏置主因。 |
| 4 | 时间/评价采样与运行间波动 | state_trace 6.65 Hz 与发布路径约 95.5 Hz Seed trace 的差异明确；高弯尾部分位数受采样口径影响。Map-B 仍只有一次运行，FA12-R2 的事件次序波动要求后续正式重复。 |

对“有多少可由 ESKF 消除”的回答：这次资料不能给出因果上限。最接近的同 Header 描述显示，XY RMSE 净差约 0.38 cm，不支持后端还能稳定消除很多总体 XY 误差；但横向误差和 Yaw 后端指标差于 Match，且高速弯尾部进一步增大，说明某些分量/局部仍存在可优化空间。不能拿连续帧当运行样本，也不能把这一次配对收益外推为重复性能。

下一轮优先做一个隔离良好的 **Map-B 单臂诊断记录补全**：保持算法、Q/P/R、地图和输入不变，给每个 LiDAR Header 记录准确 Seed 身份、scan-time prior/posterior、frontier before/after、H/P/R/S/K、状态注入和完整旋转；并以稀疏高频轨迹/二进制分块写入，检查记录开关前后事件顺序、输出节奏和接受门一致。之后再决定是优化后端姿态/延迟更新，还是回到弯道地图与 NDT 观测质量。暂不改 R/P/Q，不开发联合匹配算法。正式性能结论再按 `PERFORMANCE_VALIDATION` 每臂至少三次独立运行预注册窗口和波动门槛。

## 复算与限制

复算工具：[audit_mapb_residuals.py](../../research/adaptive_ndt_20261210/fa13/audit_mapb_residuals.py)。它输出逐状态、50 m 统计、同 Header Match/ESKF、Seed/Match、frontier G/D CSV、JSON 和空间/配对 RMSE 图。运行例见其参数说明：需要 FA12-R3 归档、SIM-1 GT 和 FA11 `segment_transfer_50m.csv`。

尝试将输出写入统一目录 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa13_mapb_residual_2026-12-17/` 时，系统返回 `Read-only file system`；`findmnt` 确认整块 NTFS 实验盘以 `ro` 挂载。本轮没有重挂载或写到系统盘；计算产物仅暂存于 `/tmp/fa13-mapb-residual/`，本文和可复算代码保存在 Git。故要求的外置 CSV/结构化统计目前无法持久化，待实验盘恢复可写后可用同一命令生成。

没有发现可从现有离线数据证明的生产滤波数学缺陷。当前结论限制为 SIM-1、单次闭环、指定地图/仿真外参及单个 80 s 窗口；Map-B 运行间方差、实际 Fusion Source 接收数、精确 NDT 输入帧数/迭代数/逐扫描耗时、NDT 使用的请求级 Seed ID、完整 K 及延迟修订前后状态均未留档。
