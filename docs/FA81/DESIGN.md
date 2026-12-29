# V1.0 维护说明

运行树为 b681018。研究仓唯一工作树，生产 d88876e5 只读。此处的配置只供隔离回放。架构与参数没有经过车辆安全认证。

## 从传感器到后验

- ROS 入口在 src/ros/eskf_node.cpp 和 node_configuration.cpp。队列区分硬件 Header、接收时刻和稳定时钟。先用静态外参把传感器轴转到车体轴。真实 Wheel 使用 EAV26 四轮，Loop44 由 bridge_eav25.py 搬运四字段和 timestamp.nanoseconds，Loop7 直接读取 EAV26，绕开旧 converter。速度正负受 CAN 编码和滑移影响，不能单独据此判别倒车。
- src/manager/imu_input_manager.cpp 对 Bosch 和 VectorNav 分别验有限性、时间单调性和 FIR。以 10 ms 内的有效近邻学习偏移，至少 20 对，更新增益为 1/min(n,200)。主源过期 30 ms 时用 500 ms 历史中的新样本接续，禁止跨过未桥接时间缺口。回切只向前。偏移学习不能消除两安装点间 α×Δl + ω×(ω×Δl) 或异步采样产生的变化。实车 Δl 约 (0.212,−0.172,0.016) m。不能检测所有有限但错误的过热输出。
- 状态为地图 ENU 下 IMU 原点位置 p、速度 v、车体至地图旋转 R、体轴陀螺和加计偏置 bg、ba。误差顺序为 δp、δv、右姿态误差 δθ、δbg、δba。保持上一 IMU 测量，ṗ=v，v̇=R(a−ba)+g，Ṙ=R[ω−bg]×，偏置随机游走。误差速度含 −R[a−ba]×δθ−Rδba。更新用全 15 阶协方差、Joseph 形式和姿态 reset。
- 设 l 为后轴到 Bosch 的车体向量，w=ω−bg，后轴 pᵣ=p−Rl，vᵣ=Rᵀv−w×l。安装于 c 的 Kistler 测得 vᵣ+w×c，测速轴使用传感器外参。Wheel 只约束滚动方向。VelocityInputManager 分轴选择，接受后才确认所有权。前端状态正常不保证创新通过。Kistler y 被接受后 100 ms 内优先，撤销旧 Radar 地图资格。Kistler 与 Radar 不能直接比较不同安装点的横速。
- RadarAdapter 按静态 TF 合并四云，容差 5 ms。R0 用负多普勒拟合平面 vx、vy、偏航角速，Huber 阈值 0.05 m/s，要求至少 30 内点、60% 共识和条件数小于 10。回放使用事件前缀中的陀螺做一致性检验，两解共享点，仅更新一次后轴 vy。轮最大值至多 0.8 m/s，运动历史约 200 ms。偏差上限 0.025 m/s，连续 3 次后方差从 0.01 降为 0.0025 (m/s)²。120 ms 内冲突可保守加权，不能延长所有权。失配、显式空拟合、拒绝、接管均不得凭旧票重入 4D。未形成四云的缺帧只靠过期。未使用 Radar vx 作独立速度更新。
- 后轴先验用 0.02 m/s 的有限标准差，间隔至少 47.5 ms。250 ms 连续条件检查轮速、偏航、横速和加速度。相对资格起点比力变化大于 0.04 m/s² 会释放。近期已融合 Radar 时不追加先验。该近似仍可能压制非常缓慢的侧滑。无 ZUPT、硬停车、横速衰减或轮胎接触传播。

## 地图与历史

原始 6D 物理门和 NIS 在副本上检查。用上次接受地图的水平航向构建前向 u 和左向 n。5D 取前向、Z 和三维姿态，4D 只取 Z 和姿态。选择矩阵 S 同时作用于残差、H 和 R。被移除的轴仍可经位置与姿态交叉协方差得到修订。NDT 通过独立 Seed 迭代，仍共享传感器与地图误差。

4D 需近期强 Radar、横速绝对值小于 0.06 m/s、轮速模小于 0.35 m/s、各轮最大值小于 0.45 m/s。Wheel、IMU、Radar 和前一地图最长年龄分别为 100、25、300、200 ms。视野内按轮事件积分速度模，按横速事件积分有符号横移。累计 0.30 m 或横移绝对值 0.06 m 退出，完整恢复且速度和横速都小于 0.01 m/s 后重新允许。轮或横速缺测不外推无限距离。5D 的独立条件要求连续安静 250 ms、低轮速、横速或近期滚动先验以及旧扫描对位移小于等于 0.12 m。它保留前向更新。

每个方向独立记录最近移除时刻和恢复路程。f=max(0.01,−expm1(−max(d/0.30,t/1s)))，到 0.99 取满。4D 退出用 f⁴，原 5D 横向退出用 f。4→5 时只恢复前向。6D 对水平协方差使用 T=uuᵀ/√Iₓ+nnᵀ/√Iᵧ，扩展单位阵后做 TRTᵀ，5D 对首行首列同步缩放。信息比是观测噪声缩放的参数，实际 K=PHᵀ(HPHᵀ+R)⁻¹。0.30 m 是经验尺度，非标定地图相关长度。静止失证约 4.61 s、0.30 m/s 约 4.61 s、3 m/s 约 0.46 s 恢复满权。没有保证单步修订上界。诊断看 forward_information 和 lateral_information，旧标量是两者最小值。

DelayedReplay 按 Header、同刻 IMU 优先、Radar 最后、事件 ID 排序。Snapshot 保存估计、保持样本、先验、资格、地图历史、来源和所有权。迟到时从前缀重算，未能跨越 IMU 缺口时恢复整个后缀。空拟合是撤销资格的历史事件，不分割积分。revised_decisions 修复接受和轴所有权变化。历史诊断记录描述当次插入时的结果，并非重放后的完整最终账本。

## 运行与接口

profiles 目录中的三份参数与实际启动输入一致。仿真使用仿真地图与外参，开启零码补偿，Radar 关闭。实车两包均关闭零码补偿。Loop44 唯一开启 radar.enabled、fa24_r0、evidence_and_vy 和 decoupled。均为 legacy_fixed、xyz_rpy、directional_map_projection 和 directional_contact。关闭 stationary、软 NHC、旧 Wheel Twist、GNSS 滤波。GPS 冷启动不等于 GNSS 持续融合。禁止混用外参。参数误配检查见 configureHandoff、configureRearModel 与 node_configuration.cpp。

1. 私有网络内启动 TF、去畸变、AHRS、global_init、NDT、估计器和旁路 Observer。读取 /initialpose3d，校验航向，set_sensor_modes 后 trigger_node，检查 activation 和 IMU、新鲜速度、滤波状态。实际输入话题见各 YAML 的 topics。地图及 NDT 参数在实验根目录各工况下。
2. Loop44 使用 /R，其他使用 /B。odom 是后轴 Raw 后验及换点协方差。seed_odom 是 NDT 的 ekf_topic_name，ndt_pose 回到估计器。shadow/D 使用 C20 姿态和物理速度，梯形积分后按车体方向 PI 跟踪 Raw。纵向时间尺度 25 ms，横向带宽 hypot(1/0.12,|v|/1.5)，积分系数 0.1。D 发布速度不包含位置跟踪补偿。smoothing.time_constant_s=0.2 属于另一路。地图系 map，子坐标 base_link，m、m/s、rad、rad/s。
3. D 协方差为 NaN，D_health 中 covariance_available=0。DPairGate 同 Header 收齐 Raw、D、健康三元组，检查有限性、Raw 协方差半正定、D 未知标记、残差不超过 0.30 m 和 50 ms 双时钟期限。未来时刻等待时钟覆盖，过期不重打戳。LOST 停 D，Inactive 后新段重新初始化。Gap 和 Excess 不靠后续普通帧自动解锁。重启应共同清空估计器、配对器和 Observer，重建初始位姿。相同 Header 的跨进程旧样本没有独立 epoch ID。
4. 生产 base_observer/src/base_observer.cpp 有 0.225 缩放与阈值检查，不能裸接 NaN 协方差。隔离版本 live.cpp 先配对、再提交快照，10 ms 定时器取最新值。质心由后轴加 R[1.332,0,0]，速度加 w×[1.332,0,0]。planner_cvxopt/src/planner.cpp 和 controller 使用 ego_loc、ego_state 等运动量，无需为 D 伪造后验协方差。当前验证不覆盖其他外部消费者。不得把 D 的 VALID 解释为精度保证。同步检查 diagnostics 的 state 等级、sensor_health、vy_valid 和来源，缺横速即降级，失效或超时停止使用。未经独立失效联锁验证禁止控制接入。
