# ESKF 内部设计

## 状态、误差与参考点

![状态与坐标变换](state_and_frames.svg)

名义状态 `(p, v, R, b_g, b_a)` 的参考点是 **Bosch IMU 原点**，`p,v` 在 map/ENU。
两路原始 IMU 向量先经适配器旋转到与 `base_link` 对齐的滤波体轴，`R` 再将滤波体轴
旋到 map，两个偏置也表达在滤波体轴。15 维误差排列为
`[δp, δv, δθ, δb_g, δb_a]`，姿态是右扰动：`R_true = R · Exp(δθ)`。
请先读 [状态定义](../include/eskf_localizer/kalman_filter/eskf_state.hpp)，再看
[IMU 传播](../src/kalman_filter/imu_propagation.cpp)、
[Joseph 更新及误差复位](../src/kalman_filter/eskf_filter.cpp) 和
[LiDAR 观测](../src/measurements/lidar_pose.cpp)。

传播用去偏角速度积分姿态、中点姿态将比力旋至 map，再加 ENU 重力。更新先检查观测
和创新，再按右扰动注入，协方差经过 Joseph 更新和 reset Jacobian。NDT 观测和 ROS
位姿输出在 `base_link`，不是 IMU 原点。杆臂变量 `ℓ` 是代码中由经过验证的
`base_link → IMU` 平移取得的值，用于 `p_base = p_imu − R ℓ`，发布的 twist
在 `base_link` 轴。不要在上游和发布层各做一次杆臂修正。

## 延迟更新和时间契约

![延迟观测回滚与重放](delayed_replay.svg)

- **物理时间**：用传感器 Header 传播和融合。标准 NDT 输出的 Header 必须代表
  它的匹配位姿所对应的扫描时刻，系统不会用固定时间补偿“修正”任意扫描。
- **接收与当前时钟**：接收时间用单调时钟观察消息新鲜度及队列等待，ROS 时钟用于
  运行状态/回放时钟检查。二者都不能替换测量或已发布状态的物理时间。
- **迟到输入**：从观测前的保留检查点按顺序重算至当前状态，同 Header 的 IMU 在
  观测之前。无有效历史或有 IMU 时间缺口时按原规则拒绝或等待，不重打戳。
  重放更改的是内部历史和后续状态，不追发旧的正式输出。
- **初始化**：新鲜初值可直接对齐，较早的初值需要真实 IMU 历史支持，不能假定
  到达时刻就是其物理时刻。收到初始化服务响应不等于正式输出已激活。

## 状态所有权与并发

| 层 | 状态所有者 | 调用方向与边界 |
|---|---|---|
| ROS | EskfNode | 接收、FIFO、epoch、参数与发布开关。IMU 独立互斥组，计算与重定位共用互斥组，多线程执行器 |
| 适配 | ExtrinsicsManager、各 Adapter | 缓存静态 TF，转换消息及单位。TF 优先，YAML 的 xyz + xyzw 为后备。OutputAdapter 记录实际正式发布 Header |
| 编排 | StateEstimator | 选择后 IMU、启动历史、待融合事件、决策缓存与按轴来源资格。是否已初始化以 replay 已提交时间为准 |
| 策略 | InitializationManager、SensorModeManager | 前者持有初值和 IMU 对齐依据，后者管理模式与 GNSS AUTO 区域 |
| 输入 | ImuInputManager、VelocityInputManager | 双 IMU FIR 与切换、速度观测选择和等待。传感器接收、选中与最终融合是三个不同事件 |
| 健康 | StateMachine、Diagnostics | 前者按最终接受记录、激活和时钟计算状态，后者发布快照。只发布健康快照及可选轻量标量，不在定位进程内写研究文件 |
| 历史 | DelayedReplay、LidarObservationManager | 保留按时间排序的事件和检查点，随重放重新判断观测 |
| 数学 | ImuPropagation、Covariance、EskfFilter、各观测模型 | 在候选状态中传播、线性化、门控及校正。核心不调用 Node、文件系统或 CSV |

锁顺序为节点状态锁再到队列锁。弹出后释放队列锁再执行。1 ms 墙钟定时器每批最多 16 项，每项后检查 3 ms 预算，无法中断单次矩阵重放。2048 项 FIFO 为初值和扫描保留两个位置，不保证过载时的传感器公平性。队列满时看丢弃计数和 `INITIALIZATION_QUEUE_FULL`，排除积压后重新搜索。重定位服务不入 FIFO。

## 源码阅读路线

1. IMU 经 `createSubscriptions → ImuAdapter → enqueueImu → processQueuedInputs → onImu → selectImuSource → processSelectedImu`，首次走初始化，后续走 replay 和 propagate，重试待融合事件，最后由 OutputAdapter 转参考点并发布。
2. 扫描经前端 Match 保留 Header，进入 `onLidar → LidarPoseAdapter → StateEstimator::submit → DelayedReplay::ingest`。检查点插入、Joseph 更新、重放后修订历史决策和健康缓存。选中 IMU 驱动 Seed 发布。NDT 的初值订阅重映射到 Seed。Raw 保留原后验，D 在后轴连续输出层独立跟踪，不反向修改滤波器。

输出快照包含已提交状态和传播使用的保持 IMU。相同 Header 的迟到观测可产生新的后验版本。Seed 仅在状态与所选 IMU 时间对齐时发布。

`include/eskf_localizer/` 只划分包内编译边界，不是安装接口。
`kalman_filter/nominal_validity.hpp` 由核心传播、滤波和状态估计共同使用，
统一检查名义状态与旋转矩阵有效性，避免不同调用路径重复实现。


## 生产精剪边界

- 低速按轴接入 Wheel/Kistler/Radar，Radar 缺失不得伪造零速；方向性 NDT 在有效运动证据下管理横纵信息，仍保留完整门控及渐进恢复。无 ZUPT、无静止过程模型。
- D 使用独立 RearTracker，Raw 和 Seed 仍据真实后验；不再为 D 计算随后会被标为未知的协方差。D_health 与配对检查仍保留。
- 10 Hz 总体诊断、1 s 摘要以及必要的失效/初始化事件继续发布；逐扫描记录仅显式开启时提供标量，不拷贝或串行化大矩阵。离线算法研究使用保留历史提交或外置插桩。核心中的 P/H/K/R 是数学计算，不能删。
- 短小适配器、无独立编译价值的观测和模式管理合入对应 .hpp；高频传播、协方差分解、重放、雷达及大型 ROS 编排仍保留独立 .cpp，避免头文件膨胀、重复 Eigen 模板编译和失去职责边界。
