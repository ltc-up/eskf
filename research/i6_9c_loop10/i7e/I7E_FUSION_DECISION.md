# I7-E：融合层分步更新消融与 E/F 方案决策

日期：2026-11-29。基于 [I7-D 审查](../i7d/I7D_FUSION_LAYER_STUDY.md)。本轮只运行独立离线原型；正式 15D ESKF 源码、参数、NDT Seed 与生产输出路由均未修改。未启动九宫格或 Loop10/Loop44 回放。

## 1. 可复现输入与实验边界

原始 `/media/ltc/T7/loop10_loc` MCAP 已包含原生产 EKF 使用的 `/localization/ndt_pose`、`/localization/twist_estimator/twist_from_ins` 及其 `/localization/pose_twist_fusion_filter/kinematic_state` 输出。使用 MCAP seek 只读取 bag 时间 920–945 s 和 1120–1145 s，前 5 s 用于原型稳定，比较 925–945 s 与 1125–1145 s 两个约 15 m/s 的原 I7-B 高速窗口；每窗口有约 20 Hz NDT、100 Hz Twist、100 Hz 原 EKF 输出。输入按 bag 接收顺序送入两组原型，固定与原记录相同的 timer Header；两组仅改变 `pose_smoothing_steps=1/5`，每份仍使用 `steps×R`。NDT 闭环输入是 bag 中**已经记录的同一序列**，原型输出没有反向驱动 NDT。

[ekf_pose_steps_ablation.py](ekf_pose_steps_ablation.py)复现已审查的 6D `X,Y,yaw,yaw_bias,vx,wz` 车辆模型、15 个延迟状态和完整块协方差、AgingQueue、NDT 回调协方差区间缩放、最近延迟块、原门控及 Twist 单次更新。启动状态从窗口首条原 EKF Odometry 估计；该消息不公开 yaw bias、所有交叉协方差、真实 timer steady dt、节点回调执行时序，故这是**同输入的独立原理消融**，不是逐字节复现或正式 EKF 改参数运行。两组完全共享这一初态与输入。20 s 评价窗内模拟输出与原记录 XY 的 P95 差均约 2.1 cm；记录输出仅用于合理性检查，绝非真值。

## 2. 原 EKF 分步更新的实际贡献

下面均为**同源 bag 的离线 6D 原型**；`recorded` 是原生产 EKF 已记录的输出。横向步长是用本序列姿态把相邻约 10 ms XY 差投影到车体横向后取绝对值。

| 指标 | 925–945 s，steps=1 / 5 / recorded | 1125–1145 s，steps=1 / 5 / recorded |
|---|---:|---:|
| 横向 10 ms 步长 P95，mm | 1.008 / **0.426** / 0.521 | 0.962 / **0.483** / 0.545 |
| 横向步长 P99，mm | 1.926 / **0.677** / 0.852 | 2.126 / **0.758** / 0.835 |
| 偏航 10 ms 变化 P95，mrad | 0.153 / **0.087** / 0.088 | 0.153 / **0.083** / 0.086 |
| 位置差分纵向速度与输出 vx 差 P95，m/s | 0.273 / **0.143** / 0.141 | 0.300 / **0.150** / 0.153 |
| 单次 pose 更新的当前 XY 修正范数 P95，mm | 5.894 / **1.200** | 6.053 / **1.355** |
| 模拟轨迹与原记录 XY 差 P95，m | 0.0217 / 0.0212 | 0.0215 / 0.0212 |
| 1/5 模拟轨迹同刻 XY 差 P95，mm | 3.04 | 3.99 |

五步在此原 6D 模型中把横向步长 P95 降低 **2.37 倍、1.99 倍**，不是微小作用；其每份修正减小，完整吸收至少跨约 40 ms 的四个后续 timer 周期。它还改善这两个窗口的偏航步长和位置差分速度一致性。不过 I7-B 中 ESKF A100 相对于原 EKF 的横向步长约为 3.90/0.52 与 3.97/0.54，即约 **7.5/7.3 倍**；这不是同一条 NDT 闭环输入，不能把 `2×` 从 `7–8×` 中直接做算术扣除，更不能说分步是全部差距的主因。[图](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7e/ablation_comparison.png>)同时展示两个完整窗口的 P95 和其中两秒的逐时刻步长。

**累计信息并非实际始终 1 份。** 两个窗口中单步原型各有 477 条位姿被成功更新、7 条超出历史；五步原型的位姿更新次数为 2351、2265，超出历史的份额分别为 68、154，NIS/距离门控拒绝为 0。按成功更新份数统计，首窗口 452/477、第二窗口 420/477 条位姿得到完整五份；其余只得到 2–4 份或在窗口尾部仍待完成。仿真计数混有窗口截断，不能直接等同原节点正式统计，但已证明 15 延迟块与多周期调度会使实际份额不固定，不能假设每条观测必然等价于一次原 R 更新。[窗口摘要 1](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7e/ablation_925_945/summary.json>)、[窗口摘要 2](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7e/ablation_1125_1145/summary.json>)。

## 3. 其余平滑因素：受控权重检查与未解耦项

原袋中 NDT 位姿的中位原始 x/y 方差约 0.102/0.104 m²、yaw 方差约 0.051/0.052 rad²；旧 EKF 回调后中位 x/y 方差约 **0.0051 m²**、yaw 约 **2.6×10⁻⁵ rad²**。当前 ESKF 固定 LiDAR R 对位置为 0.25 m²、姿态每轴约 3.05×10⁻⁴ rad²，而且是 6D + 杆臂更新。原 EKF 的单份 R 再乘 steps，全部成功时标称恢复为其回调后的 R。两套系统的观测权重和测量维度显著不同，不能直接按同一 Kalman 增益解释。[原回调](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/ekf_localizer.cpp:551)、[现 LiDAR R](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/measurements/lidar_pose.cpp:27)。

作为**单独的权重敏感性**而非 1/5 主消融，在同一 6D 模型中仅把 NDT x/y/yaw R 换成 ESKF 固定数值、其余不变：横向步长 P95 对 steps=1/5 为 1.104/0.397 mm 和 1.066/0.413 mm。五步作用仍存在；改变 R 后模拟轨迹相对旧记录的 XY P95 差增至约 0.24/0.29 m，说明权重直接影响位置结果。这个对照**不证明**当前 ESKF 使用固定 R 可以得到相同平滑，也不是精度评价。[固定 R 摘要](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7e/r_fixed_925_945/summary.json>)。

原 6D EKF 的 `p_dot=vx[cos(yaw+b),sin(yaw+b)]` 没有独立横向速度；当前 15D ESKF 的世界系速度有自由横向分量，IMU 力/姿态/零偏耦合及 6D LiDAR 杆臂可把误差投影到横向位置。原 6D 的 Twist 与 ESKF 的 Kistler/Wheel/IMU 链也不相同。这些是剩余差距的**有源码依据的机制候选**，尚未被单独量化；必须用同输入、同状态定义的控制实验进一步隔离。仅凭本次 6D 内消融不能把横向运动自由度或惯性传播定为已证实根因。[6D 模型](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/state_transition.cpp:27)、[15D 传播](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/kalman_filter/imu_propagation.cpp:17)。

## 4. E/F 线性数学与工程对照

[ef_linear_replay.py](ef_linear_replay.py)采用二维 `[p,v]` 状态、非零过程噪声、三个迟到位置观测（分别分 3/4/2 份，原始 Header 固定）、每个时刻的速度观测；A/B/C 三条位置观测的未完成份额同时存在。E 用完整联合历史状态和**所有交叉协方差**（故意不做省略块的轻量化）；F 只保存 2D 滤波状态与因素日志，每个延迟份额到达时按原始 Header 从检查点确定性重放。另以独立批量信息矩阵 `J` 与信息向量 `h` 求精确联合后验。第 5 步三个未完成因素使裁剪被拒绝且状态不变；第 7 步份额完成后才边缘化/检查点裁剪；随后仍有速度观测。非法 R、已裁剪 Header 各对 E/F 做原子失败检查。

[线性结果](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7e/ef_linear_result.json>)：18 个中间状态检查全部通过；E/F 当前状态最大均值差 `1.78×10⁻¹⁵`、P 最大差 `1.39×10⁻¹⁶`，与独立批量信息后验最大差 `3.80×10⁻¹³`；两类失败共四次保持原状态。故**线性固定观测模型下 E 与 F 均可严格维持累计信息和交错观测一致性**。结果不证明非线性 ESKF 的 SO(3) 注入、NIS、门控或实时性。

| 机制 | E：完整历史克隆 | F：原 Header 因素重放 |
|---|---|---|
| 状态所有权 | 联合均值及 `P_current,clone`、`P_clone,clone`，每次预测/更新维护全部相关块 | 当前 15D 及确定性事件日志；每释放份额从有效检查点重算后缀 |
| 关键正确性 | SO(3) 在多个状态块注入后，所有协方差块须经过对应 reset Jacobian；边缘化时不得丢掉未完成因素 | 一个物理 ID、一份原始观测门控结果、每份进度及冻结数据应随快照回滚；不能把份额改写为当前时间观测 |
| 裁剪与失败 | 未完成观测引用的旧 clone 必须保留；整次更新失败原子撤销 | 未完成观测覆盖的旧事件/IMU 必须保留；迟到份额失败不得提交事件/进度 |
| 资源风险 | 若保留 N 个 15D 时刻，密集 P 有 `(15N)^2` 项；N=10 时原始矩阵约 176 KiB，N=15 时约 396 KiB，未计临时副本 | 每份都可能重放后缀；I7-B 现有单次 LiDAR Replay 已有 P50/P95/Max 26/30/41 事件，份额增加会叠加 CPU 和队列等待，尚无实测代价 |

两者在**最终线性后验**可等价，但中途部分后验不同于一次全量融合，都会影响实时 Seed、后续门控及错误 NDT 分支恢复。若把历史查询提供给外部，还要区分 E 内部经未来观测平滑过的 clone 与“该 Header 当时的滤波后验”；不得悄悄改变现有 `DelayedReplay::at()` 语义。15D 非线性中重复线性化、姿态 reset、零偏传播及交错观测可令末态与单次更新不同；需以原始先验只门控一次，并对任何部分提交失败实现事务回滚。

本次时间指标必须分开解读：bag 中原 EKF 输出的 **Header 间隔**约 10 ms，仅证明其状态时间采样；离线原型沿用该时间轴，未测真实发布墙钟时间，因此**实际输出状态年龄与发布延迟未知**。I7-B 的约 50–70 ms NDT 观测年龄是观测 Header 到处理前沿的差，不等于 Replay 计算耗时。E/F 原型只验证数学结果，没有测 C++ 实现的 Replay 墙钟耗时或队列等待。五步的末份标称比首份晚四个 10 ms 周期，即约 **40 ms 修正吸收滞后**；历史裁剪还可能使部分份额永远无法融合。三种延迟不可合并成一个“输出延迟”，也不能用改写 Header 抹平。

## 5. FAR-LIO 对照与当前决策

FAR-LIO 的车辆模型、IMU FIR/偏置/有效性处理、DelayCompensation、缓存真实观测的周期重用、R 随年龄膨胀与有效位变化后衰减，以及 outlier 残差裁剪是互相耦合的工程体系。[I7-D](../i7d/I7D_FUSION_LAYER_STUDY.md)已逐源码定位。它可为后续车辆约束与延迟诊断提供参考；重复缓存观测的相关性和以估计输出补偿旧观测的反馈相关性没有被当前 ESKF 建模，**本轮不直接复制**。其周期发布的时间戳策略也不能代替当前真实 Header 事件语义。

**本阶段选择：保留现有 15D 单次延迟融合结构。** 分步更新在原 6D 内确实改善约两倍的步长/运动学指标，但尚未证明是 ESKF 与原 EKF 平滑差距的主因，也尚未证明进入 ESKF 后能保留横向有效修正、弯道精度和 NDT Seed 稳定性。因此未触发“先建立隔离 15D 候选”的前提；不应为约两倍的 6D 内效果立即改生产 15D 核心。E/F 线性上均成立，目前**不选 E 或 F 进入 C++ 核心**；若未来受控 15D 离线实验显示融合层分步确有净收益，再根据资源证据比较 E/F。C20/C50 仅保留历史对照，D 及输出反馈变体继续暂停。

后续若重开 15D 候选，先补同输入因果日志和可控 NDT 固定序列，在隔离估计器中对照 A、E、F：p/v/R/bg/ba/P 与历史查询、每份 NIS/信息、接纳/拒绝、第一份与末份到达滤波前沿的年龄、Replay wall time/分配、Seed 偏差、错误匹配恢复、高速弯道横向参考误差和动态响应。必须同时报告发布/传输延迟与修正跟踪滞后；不能用降低横向步长单项判定成功。无独立真值时不声明定位精度改善；真实闭环与完整 Loop44 仍留待另阶段。

## 6. 运行方法与产物

```bash
RUN=$(mktemp -d "/media/ltc/新加卷/autoeagle/eskf_data/experiments/i7-recheck-XXXXXX")
OPENBLAS_NUM_THREADS=1 python3 -B research/i6_9c_loop10/i7e/ekf_pose_steps_ablation.py --begin 920 --end 945 --settling 5 --out "$RUN/ablation_925_945"
OPENBLAS_NUM_THREADS=1 python3 -B research/i6_9c_loop10/i7e/ekf_pose_steps_ablation.py --begin 1120 --end 1145 --settling 5 --out "$RUN/ablation_1125_1145"
OPENBLAS_NUM_THREADS=1 python3 -B research/i6_9c_loop10/i7e/ef_linear_replay.py
python3 -B research/i6_9c_loop10/i7e/plot_ablation.py --input-dir "$RUN" --out "$RUN/ablation_comparison.png"
```

固定 R 敏感性实验另外传 `--ndt-r-mode eskf-fixed`。CSV/JSON/PNG 仅含短窗派生结果，原始 bag/map 未复制。原型结果不替代正式 ROS 节点的编译或车辆闭环验收。
