# I7-D：成熟融合层平滑机制完整审查与候选设计

日期：2026-11-29。范围为源码、数学及独立线性原型；**未修改正式滤波核心、参数或输出路由，未启动回放**。本文取代 I7-C 对原 EKF AgingQueue 融合次数的错误判断及其过早的“轻量克隆优先”结论。

## 1. 可核实的结论与证据边界

原生产 EKF 的 `pose_smoothing_steps=5` 同时控制队列的最大年龄和每次观测的 `R×5`。一条到达的位姿在每个定时周期被取出、年龄递增、重新放到队尾，直至第 5 次取出才删除。因此，若各次均通过门控且未清队，同一条测量**最多进行 5 次 Kalman 更新**，发生于连续的 100 Hz 周期；它不是仅调用一次更新。`twist_smoothing_steps=1` 则只更新一次。先前 I7-C 文档第 20–22 行对此描述错误，现已更正。[AgedObjectQueue](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/include/ekf_localizer/aged_object_queue.hpp:33)、[timer](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/ekf_localizer.cpp:289)、[R 缩放](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/measurement.cpp:37)。

在线性、高斯、同一观测函数和同一测量时刻的条件下，5 份 `R_i=5R` 的似然相乘与一次 `R` 等价；**原 EKF 实际实现不能直接宣称严格等价**：每轮最近延迟克隆索引可能变化、交错预测/观测改变线性化、每份重新门控，门控协方差还取最新状态的 `P_y` 而非被选延迟块，队列清空或拒绝会少于 5 份。NDT 回调又在入队前按协方差区间缩放各对角项，这也是与 ESKF 的固定 LiDAR R 不同的因素。[延迟与门控](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/ekf_module.cpp:225)、[NDT 输入缩放](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/ekf_localizer.cpp:551)。

FAR-LIO 中名为 `/virtual` 的 odometry 是日志路径；但**定时融合路径的确每周期取缓存的真实观测并前推补偿，再调用 `set_input_*`**，直至新消息覆盖或超出补偿缓存。其 `received` 位在接收后置真，所审节点没有每周期清零。`StateEstimation::step()` 每周期清零自己的 `fusion_vec_`，下个周期又被节点重新置位，故同一源样本可重复融合。这个机制与“只记录 virtual，不重复融合”的旧 I7-C 说法需要明确区分。[Node 定时融合](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:319)、[置位](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:612)、[周期更新](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/state_estimation.hpp:130)、[virtual 日志](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:552)。

## 2. 原生产 6D EKF：整条数据链

| 环节 | 实际实现 | 对平滑和可靠性的作用 |
|---|---|---|
| 状态与车辆运动 | `x=[X,Y,yaw,yaw_bias,vx,wz]`；`p_dot=vx[cos(yaw+b),sin(yaw+b)]`，不存在独立横向速度；`wz` 及 `vx` 由 twist 更新，100 Hz 积分 | 运动模型本身施加强非完整约束；横向轨迹高频变化可能天然较小，不等于更准确 |
| 输入处理 | NDT/GPS/LIO 进入同一 pose 队列；NDT 先验证并按协方差区间改写对角项；twist 有独立队列 | R、输入来源和门控共同决定修正幅度，不能只比较 `steps` |
| 时间与延迟 | Timer 用 measured steady `dt` 预测并累积延迟时间；15 个 6D 克隆形成 90D 状态；测量按 `now-Header+additional_delay` 找最近克隆 | 固定周期输出；延迟不是精确 Header 插值，而是最近周期块 |
| 扩展协方差 | 预测矩阵首块为 A、后续为移位 I，完整块协方差含现今与历史的交叉项 | 延迟观测通过 `P_{current,delay}Hᵀ` 直接修正当前块；删去交叉块即无法正确更新当前状态 |
| 重复融合 | AgingQueue 最多让同一 pose 跨 5 个周期更新；每次 R 取当前 pose covariance 的 5 倍；twist 默认 1 次 | 标称的总测量精度为单次原始 R 的精度；分散修正于时间上 |
| 门控 | pose 的延迟残差取 `x_delay,y_delay,yaw_delay`，但 `P_y=P_current(0:3,0:3)`；`mahalanobis` 返回平方距离的平方根，阈值 YAML 为 10000 | 实际门控很宽；且 P 与残差时刻不一致，不能把它作为 ESKF NIS 设计依据 |
| 输出 | 每次 timer 预测、处理 pose 后处理 twist，随后发布当前位姿和 twist；z、roll、pitch 来自独立 1D filter | 100 Hz 统一发布进一步隐藏事件间中间状态；与融合层分步作用需分开量化 |

源码：[车辆预测](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/state_transition.cpp:27)、[延迟预测](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/kalman_filter/src/time_delay_kalman_filter.cpp:47)、[延迟更新](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/kalman_filter/src/time_delay_kalman_filter.cpp:83)、[EKF pose 更新](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/ekf_module.cpp:210)、[配置](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/config/ekf_localizer.param.yaml:6)。

一条观测的实际信息量不是固定“5 次 × 1/5”这么简单。若第 j 次使用的线性化矩阵和延迟块均为同一个 H，则信息增量 `ΔΛ_j=Hᵀ(5R)⁻¹H`，五次之和 `HᵀR⁻¹H`；若门控拒绝 n 次，已提交的信息仅为 `(5−n)/5` 倍。若克隆索引、Jacobian、输入 R 或原始残差的线性化点变化，就不能对矩阵直接相加并称其等价。历史克隆估计因新信息修正后，下一次对同一原始值计算的是新残差，数学上仍可能构成似然分解，但需要明确它始终对应同一物理时刻的同一随机变量；原实现的“最近克隆”只近似这一条件。原 Kalman 基类用 `P−KHP`，并非 ESKF 的 Joseph 与 SO(3) 重置。[Kalman 更新](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/kalman_filter/src/kalman_filter.cpp:125)。

## 3. FAR-LIO：车辆动力学、升采样和误差抑制

审查本地 FAR-LIO 提交 `ef20510316ad1f8dbf2e428e4a193f700493eccd`，TAM__common 子模块 `4b19b608bdd8b6d6c60747e3fcfa1288399c3186`。它支持 2D/3D、Kinematic/NonHolonomic/SingleTrack 多种组件；不能把所有模型都当作仓库配置中同一个实际运行模式。[组件注册](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/components/state_estimation_node.cpp:24)。

1. **车辆模型与 IMU 输入。** 2D EKF 状态包含车体 `vx,vy`，位置用旋转后的两分量积分，速度变化含 `ω×v`；3D EKF 用车体三轴速度、欧拉姿态及加速度/角速度积分。`VehicleModelHandler` 在 NonHolonomic 模式将轮速映射为 `vx` 并令 `vy=vz=0`；SingleTrack 用转角求侧偏角，再给 `vx=v cosβ, vy=v sinβ`。它通过最后一组速度测量通道进入滤波，而不是只在输出时修饰轨迹。IMUHandler 先按有效性和协方差加权组合输入，可做 FIR、偏置及 2D 倾斜补偿。模型、状态机与输入预处理是一整套车辆约束，不宜从中孤立摘一个平滑参数。[2D 模型](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/ekf_2d.hpp:71)、[3D 模型](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/ekf_3d.hpp:75)、[车模](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/vehicle_model_handler.hpp:56)、[IMU](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/imu_handler.hpp:76)。
2. **DelayCompensation。** 缓存按 10 ms 输出周期更新的历史 odometry。对旧测量增加 `o_now−o_delayed`（含分数周期插值）的位姿、速度、角速度变化，使旧测量看似当前测量；缓存覆盖不足则返回失败。初始预热或负延迟时实现返回 true 而不修改输入，这一细节需要注意。该方法依赖估计器自身输出提供运动差，存在反馈相关性；它不等同于在原 Header 上做精确状态更新。[实现](/home/ltc/flyagle/3rd_party/FAR-LIO/submodules/TAM__common/tum_helpers_cpp/src/delay_compensation.cpp:19)。
3. **缓存观测的周期升采样。** Node 每个模型周期检查缓存的 `received`，补偿到当下并置位相应 pose/rotation/velocity 输入；`step()` 只融合本周期置位且 StateMachine 判为有效的量，然后清置位向量。下个周期 Node 再置位，故同一缓存原始观测可反复进入 Kalman 更新。`/virtual` 名称仅用于另外的日志路径，不能据此推断融合只发生一次。[Node](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:321)、[step](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/state_estimation.hpp:130)。
4. **协方差与异常处理。** Node 对补偿后 **pose covariance 的各存储项**执行 `R_entry←R_entry(1+virtual_scale·age)`，配置 `virtual_scale=10`；状态估计器随后只提取相应位姿/姿态对角量进行自适应 R。`KFBase` 还使 R 不低于配置下限，在传感器有效位变化时先抬高，再按周期衰减。3D 速度输入另有硬阈值、连续异常计数；Kalman 更新会用配置的 Mahalanobis/box 边界**裁剪残差**，不是 ESKF 的整条拒绝 NIS 门控。即使 R 随 age 膨胀，重复利用同一物理观测在概率上仍具相关性，不能把这一策略视为严格信息守恒。[R 膨胀](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:329)、[自适应 R](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/base.hpp:74)、[异常残差](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/ekf.hpp:57)、[配置](/home/ltc/flyagle/3rd_party/FAR-LIO/config/far-lio.yml:43)。
5. **输出时间。** Node 按固定周期更新，发布 stamp 为 `now−average_input_delay_ms`（示例配置 10 ms）。这是其周期模型的明示时间语义；不能直接移植到按真实 Header 驱动的 ESKF，也不应通过改 Header 来伪造最新状态。[发布](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:393)。

其高速车辆优势可能是持续的运动约束与密集周期输出可抑制短时横向漂移，旧观测前推可减小因固定滞后造成的错位；代价是与已融合状态相关的补偿误差、重复观测相关性、自适应 R 与 outlier 裁剪的复杂耦合。要用 FAR-LIO 机制做概率一致的 ESKF 候选，必须重新建模这些相关性；直接复制代码不能得到等价滤波。

## 4. 当前 ESKF 的时间、状态和精度对照

当前 ESKF 状态是 `p,v,R,bg,ba` 的 15D 误差状态；IMU 真实 Header 事件传播，LiDAR 6D 位姿含杆臂，固定 R 与物理门控/NIS 门控。DelayedReplay 按 Header 排序、同 Header IMU 优先；迟到观测在原事件时刻重放后缀，失败恢复快照，按 ID 与 Header/通道去重，查询同 Header 最终后验。它**没有旧 EKF 那样的扩展克隆交叉协方差矩阵**；其历史快照与重传播完成了“迟到测量作用于当前状态”的另一种精确时序实现。[Replay](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/delayed_replay.cpp:89)、[15D 传播](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/kalman_filter/imu_propagation.cpp:17)、[Joseph 更新](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/kalman_filter/eskf_filter.cpp:22)、[LiDAR](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/measurements/lidar_pose.cpp:14)。

I7-B 归档中，两个约 15 m/s 直道窗口的横向绝对 10 ms 步长 P95：旧 EKF 为 0.519/0.541 mm，ESKF A100 为 3.897/3.972 mm，B0 为 4.178/4.123 mm，C20 为 2.031/1.993 mm，C50 为 1.484/1.600 mm。旧 EKF 相对 A100 的比约 7.5/7.3；这是**输出差分指标**，不是独立定位精度。C20/C50 与同时间后验的 XY 跟踪差 P95 为 5.36/9.83 mm，弯道精度与独立真值未验。[I7-C 数据入口](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/research/i6_9c_loop10/i7c/I7C_FUSION_SMOOTHING_ASSESSMENT.md:61)。

I7-B LiDAR 事件相对提交前滤波前沿的 Header 年龄 P50/P95/P99/Max 是 54.4/64.8/72.1/86.5 ms，事件后缀重放次数 P50/P95/Max 为 26/30/41。这里的年龄不是计算耗时，也不是发布延迟。需要分离 `t_header→到达`、`到达→入队/提交`、`Replay steady duration`、`状态 slot→发布`、`发布→下游接收`；输出层 C 的 20/50 ms 时间常数属于**修正跟踪滞后**，另于上述各项。[既有时延表](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/research/i6_9c_loop10/i7c/I7C_FUSION_SMOOTHING_ASSESSMENT.md:38)。约 50–70 ms 的迟到测量若再分 5 个 10 ms 周期完成，末份在接收后约 40 ms、物理 Header 后约 90–110 ms 才进入后验；这是待验证的**时域估算**，不是实测部署延迟。

原 EKF 横向步长更小至少还可能来自：6D 无独立 `vy` 的非完整运动约束；twist 与 ESKF IMU/Kistler/轮速输入不相同；NDT 入队前 R 按区间大幅缩放而 ESKF 使用固定 6D R；6D 位姿只更新 X/Y/yaw 而 ESKF 更新完整 6D 姿态、杆臂和零偏；Q、姿态误差耦合、门控、Delay 及发布频率各不同。**不能把约 8 倍差距全归因于 5 步平滑。**

## 5. 数学条件与独立原型

对同一线性观测 `z=H x_τ+v, v~N(0,R)`，以 `K` 份方差 `K R` 测同一个 `x_τ`，信息矩阵/向量的合计为

`Σ Hᵀ(KR)⁻¹H = HᵀR⁻¹H`，`Σ Hᵀ(KR)⁻¹z = HᵀR⁻¹z`。

若分份跨时间执行，联合状态需显式包含旧时刻 `x_τ` 与当前 `x_t` 及交叉协方差 `P_{tτ}`。一次更新当前块的增益为 `K_t=P_{tτ}Hᵀ(HP_{ττ}Hᵀ+R_i)⁻¹`；预测须把交叉块按 `P_{t+1,τ}=F_tP_{tτ}` 传播，包含过程噪声与其他观测后验的一致更新。只有保留这些联合关系或等价地对全部事件确定性回放，才能在交错观测中把各份仍视为同一个旧状态的测量。仅把旧 z 在当前状态上重复 `josephUpdate`，即使每份 `KR`，也测了不同随机变量。重复使用原 R 则总信息膨胀 K 倍。

独立原型 [linear_split_check.py](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/research/i6_9c_loop10/i7d/linear_split_check.py) 设 `x1=x0+w`，其中过程噪声方差 0.4；A 测 `x0`、B 测 `x1` 并交错。结果：单次 A 与 5 份克隆 A 的最终 mean/cov 最大差 `1.39e−16`；错误地把末 3 份 A 测 `x1`，差为 `0.317`；五次都用原 R，差为 `0.720`。这验证线性信息等价所需的**同一克隆与正确交叉协方差**，不能证明 15D SO(3) 非线性系统等价。运行：`python3 research/i6_9c_loop10/i7d/linear_split_check.py`。

ESKF 多次误差注入会重置切空间，`H(x)`、残差、Joseph P、姿态 reset Jacobian 和 Bias 后续传播均会变化；因而非线性分步末值可能不同。交错的 Wheel/Kistler/GNSS 也会改变中间状态和门控，导致最终“5 份等于一次”不能仅靠线性公式保证。对错误 NDT 匹配尤其要注意：单次物理/NIS 拒绝仍必须在原先验上做；若前几份已进入后验，再判错会污染 Seed 和后续门控，除非具备完整原子回滚。

## 6. 候选融合架构与取舍

| 候选 | 数学与时域语义 | 成熟依据 / 代价 | 当前建议 |
|---|---|---|---|
| A：现有单次 Header 更新 + C20/C50 仅输出层 | 观测只融合一次；Replay 保持原 Header；平滑输出不反馈 | 当前基线最清晰，但原始后验跳变仍在 Seed 闭环 | 对照基线，保留 |
| E：旧 EKF 式 5 份信息 + 延迟状态克隆 | 每物理观测固定一个 `x_τ` 和进度，联合 `P_{tτ}`，每份 `K R`；其他观测可交错；需在最终份前显式标记部分信息 | 与原 EKF 最接近，但 15D 扩展协方差、SO(3) 重置、Replay 回滚、NDT Seed 部分后验均需重设计；计算/内存代价高 | **首选研究性实现候选**，以完整设计和线性/非线性验证为进入编码门槛 |
| F：在 DelayedReplay 中重放分份，但每份仍固定旧 Header | 必须在同一物理时刻保留测量因子/先验，份额随处理时刻释放并重放所有后续事件；结果相当于通过事件重放维护交叉信息 | 可复用已有快照，但每释放一份需重放后缀；部分进度、门控与失败回滚复杂 | 与 E 并列做成本原型；不能简单多次 `ingest` 同 Header |
| G：FAR-LIO 式补偿旧观测到现在并周期重用 | 需要建模外推误差、同源观测间相关性及状态反馈相关性；并非原 Header 观测 | 有车辆应用经验和密集输出，但概率一致性与 ESKF Header 语义差异大 | 仅做离线机理对照，不直接移植 |

**推荐的下一步不是马上改核心**：先用 E/F 的最小线性联合状态原型明确两者等价和复杂度，再用隔离的 15D 候选验证必要性。若 E 的交叉协方差更新不可接受或 F 的重放成本过大，就保留 A、继续用 C20/C50 作输出层历史对照；不能为了少写代码舍弃时间/协方差一致性。旧 EKF 的宽门控、动态 R 缩放、无横向速度模型，以及 FAR-LIO 的重复缓存融合/残差裁剪，都不能未经证据并入生产 ESKF。

候选 E 若进入 C++ 编码，边界包括：`DelayedReplay` 的事件身份与快照、历史 clone 生命周期及 covariance block；15D `KalmanFilter` 的联合 Joseph/误差注入与 reset Jacobian；StateEstimator 的单次原始门控、分份进度与输出/Seed 读取。重定位、IMU 切换、暂停/断流、模式切换、历史裁剪须清理待分份因子。Diagnostics 只加一次物理观测的接受/拒绝计数和待完成份额；不能把 5 份记作 5 条 LiDAR。Node、ROS 话题、GNSS 0/1/2 和正式路由暂时不变。

## 7. 控制实验和验收门槛

1. **先分解旧 EKF 的 8 倍差距。** 同一 100 Hz 采样计算 A/B/C 与旧 EKF 的横向残差、真实车辆横向运动、输出速度一致性；旧 EKF 内用 `steps=1/5` 对照，其余数据和配置不变。单独比较对齐后的 NDT 输入 R、门控、twist/vy、Q 与车辆模型。`steps` 对照只说明旧 6D 内部效应，不可直接外推 15D。
2. **线性候选。** 一条延迟 LiDAR 与多个交错 IMU、速度、GNSS 观测在 1/5/可缺份条件下比较精确全批后验、克隆法和 replay 法的 mean/P；验证 SPD、对称、信息守恒、任意插入顺序及回滚原子性。原型只覆盖其中最小两时刻案例，尚非完整验收。
3. **非线性候选。** 固定同一 15D 初值、完整事件载荷、原 Header 与相同门控；比较每一份及最终 p/v/R/bg/ba/P、NIS、门控、速度来源、历史查询和 Seed。记录首次分歧而非只比轨迹；量化线性化与 SO(3) reset 造成的差异，并设可接受的协方差一致性阈值。
4. **实时与安全。** 针对 50–70 ms LiDAR 事件年龄，测首份/末份进入前沿的实际延迟、反馈对误匹配的恢复时间及 NDT Seed 年龄；比较直道、高速弯道、加减速的纵横向跳变 P50/P95/P99/Max、横向独立参考误差、动态响应、连续偏差及正确观测接纳率。必须同时统计 CPU/alloc、Replay P95/P99/Max、输出状态年龄/传输延迟。不能用“更小横向步长”单独判定合格。
5. **停止条件。** 若候选提高错误匹配分支滞留、弯道横向误差、LOST/Seed 超龄或超过实时预算，即使输出更平滑也不接入正式闭环。独立真值缺失时仅报告多圈一致性和参考区间误差，不宣称绝对精度提升。完整 Loop44 与实车验收留在正式路由决策之后。

当前状态：研究审查完成，线性原型通过；候选 E/F **尚未实现、编译或回放**，无生产 GO 结论。D 与其他输出反馈变体暂停，C20/C50 仅作历史比较。
