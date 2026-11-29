# I7-C — 融合层平滑机制适用性评估

日期：2026-11-29  
依据：I7-B Loop10 既有 AB4 记录；未复制 rosbag 或地图。  
范围：参考实现、DelayeReplay 时间与数据完整性审查、已有平滑对照、下一候选方案选择。此次没有改变滤波数学或正式输出路由。

## 结论

下一步最有价值的候选是**原始 Header 上的延迟克隆状态分步信息吸收**，而不是再增加输出反馈滤波器。实现前仍须先明确似然分解和回滚语义；不能把一个测量重复成多条独立观测。该方案应作为隔离的 ESKF 融合候选，与现有 A 后验及 C20/C50/D 输出候选使用同一事件序列比较。验证前不应接入正式输出。

I7-B 数据不足以离线重建 D 或融合候选：事件跟踪表记录了 IMU 输入六维向量、位置/速度差量、偏航差及测量创新，但不含完整三维姿态、ESKF 零偏、各消息的原始完整载荷以及所有候选在同一时刻的滤波快照。此前 ABCD 短采集在 global_init 的 NDT seed 检查重试耗尽后停在 WAIT_OPERATOR，未产生可用的 D 闭环序列。因此 D 当前仅是代码候选，没有车辆数据对照结论。

## 参考机制

### 原生产 EKF

本地代码位置：`ekf_localizer/src/ekf_localizer.cpp`、`ekf_localizer/src/ekf_module.cpp`、`kalman_filter/src/time_delay_kalman_filter.cpp`，配置 `ekf_localizer/config/ekf_localizer.param.yaml`。

- `extend_state_step=15` 建立延迟状态向量；预测时移位状态并传播完整扩展协方差。观测矩阵只选择按 Header 延迟定位的状态块，但 Kalman 更新通过交叉协方差影响扩展状态中的其他时刻。
- `pose_smoothing_steps=5` 不表示把同一条观测入队并独立融合五次。位姿队列容量为 5；每次被接受的 pose 仍只调用一次 `updateWithDelay`，而其观测协方差矩阵乘以 5。这个设置降低该次更新的信息权重；它不会自动保证与 ESKF 当前一次更新拥有相同的信息总量。
- 门控使用延迟状态的先验误差协方差与残差，之后才构造 `R*5` 并更新。timer 按固定周期预测，从队列取出已到达观测，再发布该周期状态。
- 因此，可借鉴的是“Header 对齐的延迟状态和明确的信息权重”，不能把参数名误读为严格守恒信息的五段似然分解。

### PX4 EKF2 与 ArduPilot EKF3

PX4 `OutputPredictor` 用全速 IMU 推进独立输出历史，并按融合时域对齐 EKF 姿态、速度、位置；其 correction loop 对姿态以延迟相关增益校正角增量，对 P/V 误差修正输出缓存，避免把估计器延迟直接加入输出反馈环。[PX4 `output_predictor.cpp`](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF/output_predictor/output_predictor.cpp#L1345-L1590)

ArduPilot `calcOutputStates()` 同样用 IMU 前推输出、对齐 delayed EKF 状态，再向保存的输出历史施加 P/V PI 修正；姿态误差通过角增量修正，而非欧拉角低通。增益显式依赖平均更新周期和延迟。[ArduPilot `AP_NavEKF3_core.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_NavEKF3/AP_NavEKF3_core.cpp#L3528-L3798)

两者的关键工程机制是历史时间对齐、IMU 前推、缓冲区上修正，以及对延迟变化的显式处理。当前 ESKF C/D 是同 Header 后验比较后输出一条 100 Hz 候选流，历史修正不会回写已发槽位；它们没有成熟实现中的等时域状态缓冲修正。因此不应根据“临界阻尼”名称认为 D 等同于 PX4/ArduPilot，也不继续扩展 PI 或阻尼变体。

### FAR-LIO

审阅版本为 `ef20510316ad1f8dbf2e428e4a193f700493eccd`。Node 按 `now - measurement_stamp` 对输入测量使用 `DelayCompensation` 的 10 ms 栅格历史补偿；成功后将 pose covariance 每一项乘以 `1 + covariance_scale * time_diff`，并把该测量送入对应融合通道。超过缓冲范围则把启用通道标为错误。[FAR-LIO Node](https://github.com/TUMFTM/FAR-LIO/blob/ef20510316ad1f8dbf2e428e4a193f700493eccd/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp#L319-L363)；[DelayCompensation](https://github.com/TUMFTM/FAR-LIO/blob/ef20510316ad1f8dbf2e428e4a193f700493eccd/submodules/TAM__common/tum_helpers_cpp/include/tum_helpers_cpp/delay_compensation.hpp#L15-L77)

Node 中称为 virtual 的预测 odometry 在审阅版本的相应路径用于调试日志，不是重复送入滤波器的独立测量。这个分离降低了重复信息风险。若借鉴其“虚拟观测升采样”并把多份外推结果作为独立 ESKF 测量融合，会人为增加信息；协方差膨胀也只是按延迟减弱权重，不会把延迟误差变成精确的随机模型。FAR-LIO 的周期车辆模型、区域/姿态输入和协方差策略不能直接替换 ESKF 的 Header 事件传播与 DelayedReplay。

## DelayedReplay 时间基准审查

`DelayedReplay::ingest()` 按 Header 排序、IMU 同 Header 优先；插入迟到事件时原子重放受影响后缀，遇到传播失败恢复原快照。事件 ID 和 Header/通道重复检查在插入前执行。观测在原 Header 状态上门控和更新，再由 IMU 历史传播到当前滤波前沿。这与输出层“误差跟踪滞后”是不同机制。

既有 I7-B event trace 可测得 `frontier_before - event_header`，它是**提交时事件相对滤波前沿的时间差**，混合了传感器/算法出数延迟、传输与事件队列积压，不能单独叫传感器硬件延迟：

| 来源 | 样本数 | 事件年龄 P50 / P95 / P99 / Max |
|---|---:|---:|
| LiDAR | 4,796 | 54.4 / 64.8 / 72.1 / 86.5 ms |
| Kistler | 59,805 | -1.5 / 1.1 / 3.7 / 13.0 ms |

LiDAR trace 中 Replay 后的滤波前沿仍领先该观测约 54–65 ms（P50/P95），Replay 记录事件数 P50/P95/Max 为 26/30/41。这里可确认的是观测 Header 年龄和回放后缀长度，不是计算耗时。虽然节点测量单次 Replay wall duration 并定期打印窗口最大值，但 I7-B telemetry 没有保留该字段；因此不能从这份归档给出 Replay CPU 耗时分布。

AB4 的 B0/C20/C50/D 比较输出在每个 100 Hz Header 槽位生成，无额外调度等待；只在已有 IMU 前沿覆盖该槽位时发布。按调度规则，常规无追赶情况下候选状态相对最新 IMU 前沿的**传感器时域年龄在 0–10 ms 内**，但候选 CSV 未同时记录发布时的前沿，故没有逐样本实测年龄。ROS Header 到订阅者回调的 wall-clock 发布/传输耗时也未与 bag clock 建立同一时钟映射。C20/C50 的 20/50 ms 是误差修正跟踪时间常数，不是输出状态年龄；C 的同时间后验位置偏差 P95 分别为 5.36/9.83 mm。

| 时间项 | 现有证据 | 当前可下的结论 |
|---|---|---|
| 观测时间年龄 | event trace `frontier_age_ms` | LiDAR 多为 50–70 ms 迟到；Kistler 大多近实时 |
| DelayedReplay 计算耗时 | 节点有 steady-clock max 统计，历史采集未记录 | 无法从 I7-B 量化 |
| 候选状态年龄 | 调度逻辑要求 IMU 覆盖 100 Hz 槽位；采集未同步记录 frontier | 规则上最多约一个 10 ms 槽位，尚无实测分布 |
| 输出传输/发布耗时 | 候选 CSV 用 steady-clock 收到时间，未同步 ros clock | 无法分离测量 |
| 修正跟踪滞后 | C 参数和同 Header 后验差 | C20/C50 时间常数 20/50 ms；P95 位置差 5.36/9.83 mm |

## 既有平滑对照

两个正常高速直道窗口的速度约 15 m/s。下图横向绝对位移步长 P95（约 10 ms）显示，C20/C50 比 A100/B0 平滑，但仍明显高于原生产 EKF。原 EKF 是独立运行参考轨迹，不是真值。

| 窗口 | 原生产 EKF | A100 | B0 | C20 | C50 |
|---|---:|---:|---:|---:|---:|
| 925–945 s | 0.519 mm | 3.897 mm | 4.178 mm | 2.031 mm | 1.484 mm |
| 1125–1145 s | 0.541 mm | 3.972 mm | 4.123 mm | 1.993 mm | 1.600 mm |

![I7-C 既有高速窗口横向步长对照](i7c_existing_lateral_p95.png)

C50 相比 C20 降低了步长，但同时间后验位置偏差由 5.36 mm 增至 9.83 mm。I7-B 在这些窗口中 C50 的位置导数与旋转后 body twist 差 P95 为 0.238–0.243 m/s，C20 为 0.298–0.299 m/s；这不是独立速度真值。现有数据没有 D 序列，也没有弯道横向定位真值或每候选精确 state age。不能据此选择正式接管方案。

## 下一实现选择：融合层候选如何守住信息与时间语义

最值得验证的是一个**同一测量似然、渐进注入到实时后验的延迟克隆候选**，其推导和目标需限定为：

1. 一条物理观测仍只有一个原始 Header、一个通道身份、一次完整 NIS 门控和一个去重 ID；不可把外推的 virtual pose 当成新独立观测。
2. 在事件的原 Header 建立/保留测量时刻克隆，维持它与当前 15D 状态的交叉协方差；只在该克隆上分成 K 份条件更新，每份噪声协方差使用 `K·R`。静态线性高斯条件下 K 份的总信息等于一次 R 更新；要把这一点推广到随时间传播的 ESKF，必须验证克隆状态、过程噪声和交叉协方差的联合更新，不能靠重复调用当前 15D Joseph 更新近似。
3. 用同一去重事件维护分份进度；DelayedReplay 回滚必须能恢复该进度并确定性重放。门控只在原观测/原先验上做一次，分份过程中不重新做独立 NIS，也不生成额外健康计数。
4. 一次观测全部分份完成后，候选当前后验必须与基线一次性更新在同一 Header、同一测量输入下收敛到等价结果（线性确定性测试先达到数值容差；非线性模型再量化离散误差）。未通过此项，不能声称累计信息守恒。
5. 只在隔离候选估计器或可确定性复现的离线数据上比较；A 继续作为唯一生产输出/Seed。需增加与发布槽位同步记录的滤波前沿、处理 steady duration、原始观测 Header、分份进度以及输出 receive wall time，才可分离状态年龄、计算延迟和发布延迟。

这是下阶段应先做的小型数学/离线原型，不是本报告已证明正确的算法。若实现完整克隆交叉协方差成本或非线性等价验证失败，回退到唯一可证明的信息一致路径：保留当前单次延迟观测更新，平滑仅留在隔离输出层。`R *= 5` 可作为原 EKF 参数的经验对照，但必须标明其降低本次观测信息权重，不能冒称“同观测总信息守恒的分步更新”。

FAR-LIO 路径可作为另一个单独的延迟误差对照：按实际 header age 对**唯一真实测量**进行车辆状态历史补偿，再用经验证的时延不确定性模型调整 R；不要融合 debug virtual output。先做数据回放测量时延和补偿误差，不将其和 ESKF 的延迟状态重传播混在一项实验中。

## 决策与边界

- **当前不选择 D。** D 没有有效 Loop10 比较数据；已有短采集因 global_init 三次 NDT seed 校验失败停止，不是 D 算法失败。
- **当前不选择 C50 作为生产方案。** 它在步长平滑上优于 C20，但增加后验跟踪偏差；无独立真值、协方差校准和闭环回归支撑。
- **下一步建议**：先完成克隆状态分步似然的离线数学原型和时间字段补齐设计，再决定是否编码隔离候选；不添加 PI、临界阻尼的变体，不改 A 正式输出路由，不运行长回放。
- 不处理 Bosch-only Deskew 依赖；该问题属于独立工程任务。

## 证据与可复现

指标来源：`../runs/AB4_i7b_target_0_1160_domain42/analysis/summary_i7b.json`、`i7b_runtime_audit.json`、`original_ekf_target.csv` 和 `event_trace.csv`。派生表和图由 `analyze_i7c_baseline.py` 生成；没有复制 rosbag/map。
