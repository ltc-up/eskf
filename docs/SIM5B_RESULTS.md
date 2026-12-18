# SIM-5B：车辆运动学辅助与多源融合精度优化

研究基线为 SIM-1 B 组 ESKF + NDT-OMP；承接 SIM-5 提交 `3c4c25d`。生产工程、地图、GT 契约与配准算法保持不变。实验输出及构建目录统一位于 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B/`。

## 结论摘要

1. 现行 1 m/s 规则使低速 Kistler vx 被 Wheel 代替。仿真中经状态和时间校验的 Kistler 更准，开启可靠性优先策略的 100 s 固定观测回放把低速 XY P95 从 0.4104 m 降到 0.4007 m；高速弯道横向 P95 基本不变。该开关默认关闭，以保留实车低速保护，不能据此取消保护。
2. Kistler vx/vy 已以 0.26 (m/s)² 的逐轴 R 更新。vx、vy 各自 0.5R/2R 的受控实验均未取得无明显副作用的稳定定位收益。高精度仿真测量与较大的现行 R 之间存在不匹配，但不能直接把仿真误差平方当作 R：未建模杆臂、时间相关和与其他观测的相关性仍会影响一致性。
3. Bosch 陀螺在两次 LiDAR 更新间的短时 Yaw 增量与 GT 极接近；车辆自行车模型和后轮差速模型的误差大得多，不具备替代或独立增强这一传播的证据。M2 还使用同一 Bosch 角速度进行 Kistler 杆臂换算，不能作为独立 Yaw 观测。
4. 将 LiDAR Yaw 测量标准差由 1° 改为 0.5° 的完整固定观测实验显著降低 Yaw，但高速弯道横向 P95 上升 3.5 cm、全程横向 P99 上升 3.2 cm。该配置撤回。

## 输入、物理语义与现行仲裁

复用 SIM-0 原始 MCAP、SIM-1 B 组输出 MCAP 与 SIM-5 的速度诊断。GT 仅在离线评分中使用；统一使用原始 GT Header 时间网格、原 GT 契约和 30 ms 最大输出时间差。Kistler `velocity_raw` 单位 m/s，传感器位于车体前方，不能把其横向速度直接当成后轴横向速度。Wheel 消息为四轮 rad/s；现行适配器用后轮均值和 0.30672 m 半径形成车体纵向速度。Bosch IMU 输出车体角速度；世界系 Yaw 导数还受 Roll/Pitch 和角速度其他分量影响。

`VelocityInputManager` 在状态、时间和数值检查通过后，原规则于 Kistler vx ≥1 m/s 时选 Kistler vx 并抑制同期 Wheel；否则 Wheel vx 回退，Kistler vy 可独立保留。基线已接纳 46,579 个 Kistler、4,633 个 Wheel 事件。新增 `kistler.reliability_first_low_speed` 只改变通过既有检查的低速 Kistler vx 与 Wheel 的优先级；Kistler 不可用时仍回退 Wheel。不使用两源差值判断 Kistler 故障，因为差值本身不能判定哪一方错误。SIM-5 原始数据中两源差值 >0.5 m/s 的 2,244 点，Wheel 更接近 GT 的比例只有 0.94%。该仿真证据不足以覆盖历史实车失效模式。

现行 Kistler 模型为 `h=A[Rᵀv+(ω−bg)×r]`，误差状态次序 `[δp,δv,δθ,δbg,δba]`，对应非零 Jacobian 块 `H_v=A Rᵀ`、`H_θ=A skew(Rᵀv)`、`H_bg=A skew(r)`。它通过姿态和零偏交叉协方差间接影响 Yaw、位置。`ω` 是同一 Bosch IMU 的保持值，已用于预测；若进一步减小 R 而忽略此共同信息及传感器误差的时间相关性，可能使滤波器过度自信。新增分轴 R 只改变 x/y 噪声权重，不新建独立观测源。

## M0–M3 横摆率验证

研究脚本 `research/sim5b/analyze_yaw_models.py` 在原始 MCAP 上对齐 Header。工程参数为轴距 2.971 m、后轮距 1.524 m、转向传动比 57.3，来自当前控制工程配置而非 GT 拟合；它们尚未被证实完全等于仿真车的实际几何。Kistler 到后轴的前向距离取 3.157 m。M0 是 Bosch `ω_z`；M1 为 `vx tan(δ)/L`；M2 为 `[vx tan(δ)-vy,rear]/L`，其中 `vy,rear=vy,K−3.157ω_z`；M3 为 `(vRR−vRL)/track`。GT 车体 Yaw 数值导数只是离线近似参照，不参与估计。

| 工况 | 样本 | M0 RMSE | M1 RMSE | M2 RMSE | M3 RMSE |
|---|---:|---:|---:|---:|---:|
| 全程 | 47,200 | 0.0023 | 0.0564 | 0.1696 | 0.0659 |
| 高速直道 | 22,793 | 0.0011 | 0.0202 | 0.0666 | 0.0338 |
| 高速弯道 | 7,761 | 0.0035 | 0.1021 | 0.3547 | 0.1338 |
| 加速 | 16,601 | 0.0023 | 0.0512 | 0.1521 | 0.0820 |
| 制动 | 13,363 | 0.0028 | 0.0685 | 0.2124 | 0.0565 |

单位均为 rad/s。低速、不同侧偏角分层及 P95/均值详见外置卷 `yaw_models.json`。M1/M3 在高速弯道误差分别约为 M0 的 29/38 倍。M2 的杆臂换算直接复用 M0，新增信息不独立，且在当前参数下误差更大。考虑几何不确定性、轮胎侧滑和 Wheel 纵向失真，不应把上述模型当作全程 Yaw 伪观测；本轮未向滤波器添加运动学约束或全程 `vy=0`。

## Yaw 传播与融合诊断

`research/sim5b/analyze_gyro_intervals.py` 积分原始 Bosch IMU，在连续 LiDAR Header 间隔与 GT Yaw 增量比较，限定间隔 <0.2 s。全程 4,559 个间隔的增量 RMSE 0.00315°，高速弯道 751 个间隔 RMSE 0.00439°、绝对 P95 0.00903°。SIM-5B 分工况全频 Yaw 年龄复算（`analyze_yaw_age_conditions.py`）中，高速弯道 0–20/20–50/50–80/80–120 ms 的状态 Yaw RMSE 依次为 0.1491/0.1460/0.1448/0.1470°，没有间隔内逐渐增大的迹象。增量指标与状态绝对 Yaw 指标不同，不能直接相减推算单次观测收益。

完整强 Yaw 权重回放记录了 4,597 次已接纳 LiDAR 的同 Header 更新。Yaw 对 Yaw 创新的增益中位数为 0.126，单次实际 prior→posterior Yaw 修正绝对 P95 为 0.017°；高速弯道分别为 0.115 和 0.024°。最初研究日志用 Eigen Euler 表示出现偶发等价分解的 π 分支差异，因此不报告该份日志的 prior/match/posterior 对 GT 逐事件误差。在线估计未使用 GT。源码现已改用 `atan2(R10,R00)` 记录 Yaw，后续诊断将使用无分支歧义的表示。

当前 ESKF 以 Bosch 三轴角速度传播，15D 误差状态含陀螺零偏；LiDAR 6D 位姿观测通过姿态与交叉协方差修正 Yaw/bg。生产 EKF 和 FAR 的航向状态、输入与观测契约不同，不能仅用最终 Yaw 数值推断某一更新公式优越。新增研究日志 `research.lidar_header_yaw_path` 保存同一 LiDAR Header 下的 prior/match/posterior Yaw、bgz、创新、Yaw 增益和位置实际修正，以避免用不同频率统计冒充单次更新效果。

SIM-3 已定点核对 FAR 的 `StateEstimation3DEKFKin`：9D `[p,Euler角,v]` 用 IMU 预测并对 LiDAR 位姿作 EKF 更新，参考角伪测量仅启用 Roll/Pitch，Yaw 关闭。FAR 的 Yaw 优势因而不能简单归因于额外航向伪测量。生产 EKF 与 ESKF 的速度来源和状态模型亦不同；本轮仅将二者作为结果参照，不重开完整架构审查。

## 文献与候选选择

- [RINS-W](https://arxiv.org/pdf/1903.02210) 对车辆非完整约束与零速条件作显式判别：侧向/竖向速度伪观测的观测矩阵本质上是车体速度对状态速度、姿态的 Jacobian，测量噪声应随运动状态改变。高速赛车存在侧偏，故拒绝全程零侧速；现有 Kistler 已直接给出 `vy`，新增同方向伪观测又会重复计数。
- [Invariant filtering for wheeled vehicles](https://arxiv.org/pdf/2409.07050) 通过群结构误差与轮速、GNSS 杆臂约束改善某些运动条件下的线性化一致性；完整移植需要更换状态误差定义、传播和更新 Jacobian，本轮的现有数据没有证明该改造能改善目标 XY/Yaw。
- [IEKF observability analysis](https://arxiv.org/pdf/1903.05384) 提醒线性化方式与不可观测方向影响一致性。现有系统有地图 LiDAR 绝对位姿锚定，不能把无地图纯惯性系统的可观测性结论直接搬用。
- [车辆运动约束辅助惯性导航](https://ieeexplore.ieee.org/abstract/document/964672) 的侧向非完整约束依赖低侧滑假设；该条件在本赛道高速弯道不满足。M0–M3 数据进一步支持暂缓角速度伪观测。

因此本轮实际实验选择最小、可逆的观测 R 分轴控制、低速可靠性优先与 LiDAR Yaw 权重对照，各自独立运行，基线默认行为不变。

## 固定观测短窗口结果

固定输入来自 SIM-1 B 组输出 MCAP，含原始 Bosch/Kistler/Wheel 与 LiDAR Match，不冻结速度仲裁结果；同一前 100 s 记录窗口在共同的 8,910 个 GT 100 Hz 点评分。该窗口从初始化后约 90 s 有效。复跑基线与原 SIM-1 B 组的 XY RMSE 仅相差 0.000003 m，弯道横向 P95 相差 0.000005 m，证明回放路径吻合。下表每次只改变一项。

| 配置 | XY RMSE m | 全程横向 P95 m | 高速弯道横向 P95 m | 高速弯道 Yaw P95 ° |
|---|---:|---:|---:|---:|
| 基线，Rvx=Rvy=0.26，Yaw std=1° | 0.34319 | 0.25246 | 0.33909 | 0.33178 |
| Kistler vx 0.5R | 0.34417 | 0.25503 | 0.32966 | 0.33427 |
| Kistler vx 2R | 0.34322 | 0.24995 | 0.34699 | 0.32949 |
| Kistler vy 0.5R | 0.34298 | 0.25176 | 0.33845 | 0.34253 |
| Kistler vy 2R | 0.34356 | 0.25409 | 0.34031 | 0.31387 |
| 低速 Kistler 优先 | 0.34109 | 0.25231 | 0.33914 | 0.33098 |
| LiDAR Yaw std=0.5° | 0.34169 | 0.20518 | 0.37754 | 0.19837 |

完整指标、分工况、P99/Max 和共同网格见 `common_R_series.json`、`common_LOW_K.json`、`common_YAW_half.json`。低速优先配置中，Kistler vx 接纳数由 5,519 增至 9,059；低速 XY P95 从 0.41039 m 降到 0.40072 m。基线 Kistler 增益日志表明，排除初始化前 20 s 后，单次 vx 更新对 Yaw 的绝对修正 P95 约 0.000139°，vy 约 0.001396°；因此不能期待仅调整速度 R 就产生大幅 Yaw 收益。该数值是 K×创新的单次线性化修正，并非所有状态耦合效果的上界。

### 强 Yaw 权重的完整固定观测复核

用全部记录时长、46,428 个共同 GT 100 Hz 点重跑 0.5° Yaw 标准差，原 SIM-1 B 组输出为对照。LiDAR Match、地图、初始化、NDT 配置均与基线一致；此结果只代表固定 Match 条件。

| 指标 | 基线 | Yaw std=0.5° |
|---|---:|---:|
| 全程 XY RMSE m | 0.32141 | 0.31653 |
| 全程 XY P95 m | 0.4951 | 0.4933 |
| 全程纵向 P95 m | 0.4793 | 0.4780 |
| 全程横向 P95 / P99 m | 0.2743 / 0.3595 | 0.2758 / 0.3910 |
| 高速弯道横向 P95 / P99 m | 0.3459 / 0.3800 | 0.3811 / 0.4150 |
| 高速弯道 Yaw P95 ° | 0.2938 | 0.1865 |
| 制动横向 P95 m | 0.3478 | 0.3786 |

完整数据在 `common_YAW_half_full493.json`。Yaw 收益伴随目标高速弯道横向尾部、全程横向 P99 和制动横向误差明显恶化，故不进入闭环、不保留这一单独权重修改。先前 `YAW_half_full` 使用 472.1 s 截断了原 MCAP 的 492.2 s 记录时长，已中止；有效完整运行标记为 `YAW_half_full493`。

## 低速可靠性优先闭环结果

SIM-1 B 组完整输出为闭环基线；候选固定同一 NDT-OMP 前端、地图、输入 bag、初始化契约及评分方式，仅开启 `kistler.reliability_first_low_speed`。有效全程候选运行在 `eskf_ndt_omp_lowK_closed_full_valid`，共同评分网格 46,428 点（GT 总量 47,203，覆盖 98.36%），事件记录有 4,600 次已接纳 LiDAR 更新和连续 ESKF Tracking。由于闭环会改变 NDT Seed 和后续 Match，这组差异包含融合策略对配准反馈的系统级影响。

| 指标 | SIM-1 B 基线 | 低速 Kistler 优先 | 差值 |
|---|---:|---:|---:|
| 全程 XY RMSE m | 0.32141 | 0.32086 | −0.00055 |
| 全程 XY P95 m | 0.49505 | 0.49455 | −0.00050 |
| 全程纵向 P95 m | 0.47928 | 0.47890 | −0.00038 |
| 全程横向 P95 / P99 m | 0.27427 / 0.35954 | 0.27436 / 0.35936 | +0.00009 / −0.00018 |
| 全程横向 Max m | 0.39455 | 0.39615 | +0.00160 |
| 高速弯道横向 P95 / P99 m | 0.34585 / 0.38001 | 0.34531 / 0.38046 | −0.00054 / +0.00045 |
| 高速弯道 Yaw P95 ° | 0.29378 | 0.29354 | −0.00024 |
| 低速 XY RMSE / P95 m | 0.37857 / 0.48766 | 0.37670 / 0.48766 | −0.00187 / 0 |

分工况、加速/制动、P99 与最大值见 `common_lowK_closed_full_valid.json`。短窗口中看到的低速 P95 改善在完整闭环中没有延伸到低速尾部；全程及高速弯道收益均处于 1 mm 以内，横向最大误差略有增加。候选完整闭环仅做一次，SIM-1 基线也只有既有一次运行；如此微小差异不足以判为稳定可复现收益。NDT 匹配记录 442 次，match 时间 P50/P95/P99/max 为 9/38/51/58 ms，预处理为 1/2/3/3 ms；这只是本仿真机器和本次运行的时延记录，不能作为实车实时验收。故低速可靠性优先保留为默认关闭的实验选项，不推荐在当前证据下切换默认仲裁策略。

## 实现、构建和复算

`OpticalVelocityMeasurement` 新增可选 `variance_x/y`，未设置时沿用原 0.26 (m/s)²；`OpticalVelocityObservation` 对 x/y 或 y-only 事件使用正确的逐轴 R。节点参数 `kistler.axis_variance_m2s2` 默认 `[0.26,0.26]`，并在启动时检查两个正有限值。`VelocityInputManager` 的 `kistler.reliability_first_low_speed` 默认 false。新增诊断参数 `research.kistler_gain_path` 与 `research.lidar_header_yaw_path` 默认空。测试覆盖分轴 R、y-only R 与低速仲裁。构建、测试产物及全部回放日志在外置卷。

复算脚本在 `research/sim5b/`：`analyze_yaw_models.py`、`analyze_gyro_intervals.py`、`analyze_yaw_age_conditions.py`、`analyze_header_yaw.py`、`run_fixed.py`、`score_common.py`、`run_closed_loop.py`。固定回放须先 source ROS 2 Jazzy、生产工作区 install 及 SIM-5B 外置卷 install；例如 `python3 research/sim5b/run_fixed.py --tag B0_100s --duration 100 --rate 1`，随后调用 `score_common.py` 对相同样本集评分。闭环还必须在 `AMENT_PREFIX_PATH` 和 `LD_LIBRARY_PATH` 中优先加入 SIM-1 冻结的 `phase_i10p5_high_speed_recovery_2026-12-06/install/frontend_gicp` 及 `SIM-1/install_fusion/lidar_fusion_undistorition` 安装前缀。

## 无效运行记录与最终阶段决策

早期第一次 `eskf_ndt_omp_lowK_full` 回放错误地载入生产安装中的前端，NDT 因默认地图路径 `/home/a2rl/map_261016.pcd` 不存在而未启动，事件记录中 LiDAR 更新数为零；其巨大定位误差是**无 LiDAR 的无效运行**，不用于评分。随后曾中止一次 472.1 s 截断回放；最终使用 SIM-1 冻结前端与融合包完成了有效 492.2 s 全程候选闭环，见上一节。无效运行及原因保留在外置卷。

阶段决策：现有证据不支持保留可默认启用的正常工况精度改动。Kistler 分轴 R 的短窗口对照没有稳定收益；低速 Kistler 优先在短窗口有小幅改善，但全程闭环变化小于 1 mm、尾部无一致改善且候选仅一次运行，因此维持默认关闭；LiDAR Yaw 加权改善 Yaw，却明显加重高速弯道横向尾部，已撤回。M0–M3 均不支持将车辆模型作为可靠且独立的横摆率伪观测，故未添加运动学更新。当前正常工况精度优化阶段可暂告一段落；后续建议转向异常观测、定位退化、短时失效及漂移恢复。生产默认仲裁行为不变，新增开关仅供受控验证。代码和复算脚本已提交本地 Git，未 push。
