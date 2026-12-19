# ESKF Localizer

ROS 2 Jazzy 的 15 维误差状态定位器。NDT 在独立前端完成点云配准，本节点消费
标准 `PoseWithCovarianceStamped`，融合 IMU 和速度观测，不直接处理点云，也不替代
NDT。当前主线用于工程集成与影子运行，不代表已取得实车接管资格。

## 1. 先看数据怎么走

![ESKF 输入、核心与发布链](media/architecture.svg)

- **ROS 接入**：`EskfNode` 和 `adapters/` 校验消息、TF、Header，排队后交给估计器；
  初始化、重定位与正式发布各有独立资格。
- **估计器（`estimation/`）**：`StateEstimator` 负责初始化、IMU 与 Kistler/Wheel 选择、等待 IMU 覆盖的
  观测和健康状态修订。`DelayedReplay` 按测量时间提交事件，是正常融合结果的唯一来源。
- **数学与观测**：`kalman_filter/` 定义传播、误差注入和协方差更新；`measurements/`
  定义各传感器残差、雅可比和物理约束。ROS 消息类型不进入核心。
- **发布**：`OutputAdapter` 将 IMU 原点的估计换算到 `base_link`。独立的 Seed、
  预测与正式里程计作用不同；`OutputPredictor` 的可选对照输出不回写滤波器。

按职责查代码：[`ros/eskf_node.cpp`](src/ros/eskf_node.cpp) 是节点入口与消息调度；
[`node_configuration.cpp`](src/ros/node_configuration.cpp) 管参数和组装，
[`node_diagnostics.cpp`](src/ros/node_diagnostics.cpp) 管状态和观测诊断，
[`node_research_trace.cpp`](src/ros/node_research_trace.cpp) 管研究追踪与 Shadow，
[`node_output.cpp`](src/ros/node_output.cpp) 管发布调度。滤波所有权没有因为拆文件而改变。

## 2. 状态、误差和参考点

![状态与坐标变换](media/state_and_frames.svg)

名义状态 `(p, v, R, b_g, b_a)` 的参考点是 **Bosch IMU 原点**；`p,v` 在 map/ENU。
两路原始 IMU 向量先经适配器旋转到与 `base_link` 对齐的滤波体轴；`R` 再将滤波体轴
旋到 map，两个偏置也表达在滤波体轴。15 维误差排列为
`[δp, δv, δθ, δb_g, δb_a]`，姿态是右扰动：`R_true = R · Exp(δθ)`。
请先读 [状态定义](src/internal/eskf_localizer/kalman_filter/eskf_state.hpp)，再看
[IMU 传播](src/kalman_filter/imu_propagation.cpp)、
[Joseph 更新及误差复位](src/kalman_filter/eskf_filter.cpp) 和
[LiDAR 观测](src/measurements/lidar_pose.cpp)。

传播用去偏角速度积分姿态、中点姿态将比力旋至 map，再加 ENU 重力。更新先检查观测
和创新，再按右扰动注入；协方差经过 Joseph 更新和 reset Jacobian。NDT 观测和 ROS
位姿输出在 `base_link`，不是 IMU 原点。杆臂变量 `ℓ` 是代码中由经过验证的
`base_link → IMU` 平移取得的值，用于 `p_base = p_imu − R ℓ`；发布的 twist
在 `base_link` 轴。不要在上游和发布层各做一次杆臂修正。

## 3. 延迟更新和时间契约

![延迟观测回滚与重放](media/delayed_replay.svg)

- **物理时间**：用传感器 Header 传播和融合。标准 NDT 输出的 Header 必须代表
  它的匹配位姿所对应的扫描时刻；系统不会用固定时间补偿“修正”任意扫描。
- **接收与当前时钟**：接收时间用单调时钟观察消息新鲜度及队列等待；ROS 时钟用于
  运行状态/回放时钟检查。二者都不能替换测量或已发布状态的物理时间。
- **迟到输入**：从观测前的保留检查点按顺序重算至当前状态；同 Header 的 IMU 在
  观测之前。无有效历史或有 IMU 时间缺口时按原规则拒绝或等待，不重打戳。
  重放更改的是内部历史和后续状态，不追发旧的正式输出。
- **初始化**：新鲜初值可直接对齐；较早的初值需要真实 IMU 历史支持，不能假定
  到达时刻就是其物理时刻。收到初始化服务响应不等于正式输出已激活。

## 4. 默认 ROS 契约

主题和传感器选择以 [通用 YAML](config/eskf_localizer.yaml) 和实际启动参数为准。

| 接口 | 默认值 / 语义 |
| --- | --- |
| LiDAR 输入 | `/localization/ndt_pose`，`map → base_link`，原始 scan Header |
| 初始化 | `/initialpose3d`；使用车上已核对的位姿和参考系 |
| 正式输出激活 | 节点的 `trigger_node`（SetBool）；请求可等待源健康，再实际放行 |
| Seed | `/localization/eskf/seed_odom`，已提交状态，可在正式发布激活前可用 |
| 预测位姿 | `/localization/eskf/prediction`，独立于正式发布门，用于观测与接入 |
| 正式里程计 | `/localization/pose_twist_fusion_filter/kinematic_state`，激活后发布 |
| 兼容位姿 | `/pose`、`/localization/pose_with_covariance`，与正式里程计同 Header，`map` 下的 `base_link` |
| 兼容滤波速度 | `/twist`、`/twist_with_covariance`，`base_link` 轴，与正式里程计同 Header |
| Observer 传感器辅助 | `/localization/acc_lowpass`、`/localization/twist_estimator/twist_from_ins`，保留传感器 Header，不是正式滤波速度 |
| 健康与诊断 | `/eskf_state` 和节点诊断；区分收到消息、成功融合、能否发布 |

默认 IMU 使用 Bosch，VectorNav 可后备；Kistler/Wheel 依据有效和足够新鲜的速度
观测仲裁。GNSS 默认关闭；启用 AUTO 时，`gnss.auto_region` 由部署配置提供现有车辆的
轨迹范围，设 `enabled: false` 即只按 GNSS 健康条件判定，不使用赛道规则。
兼容位姿与速度直接使用正式里程计中已转换到 `base_link` 的状态与协方差，不再传播或更新滤波器。
车辆集成由 Observer 发布动态 `map → base_link`；本包不广播该变换。回放应隔离原包旧定位／动态 TF，
且 Foxglove Bridge 必须与回放使用同一 ROS 域。连接 Observer 或控制之前，确认正式话题
只有预期发布者。影子接入须单独重映射所有正式输出，不应抢占生产话题。

## 5. 构建、检查与 Review

```bash
# 在本包根目录、未加载其他 overlay 的终端运行
source /opt/ros/jazzy/setup.bash
D="$PWD/.local-build"
M="${AUTO_EAGLE_SRC:?请指定 auto-eagle 的 src 目录}/a2rl_message"
colcon --log-base "$D/log" build --base-paths "$M" "$PWD" \
  --packages-select a2rl_bs_msgs eav25_bsu_msgs eav26_bsu_msgs vectornav_msgs eskf_localizer \
  --build-base "$D/build" --install-base "$D/install" --symlink-install \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
source "$D/install/local_setup.bash"
ros2 pkg prefix eskf_localizer
colcon --log-base "$D/log" test --build-base "$D/build" --install-base "$D/install" \
  --packages-select eskf_localizer --return-code-on-test-failure
colcon test-result --test-result-base "$D/build/eskf_localizer"
ros2 launch eskf_localizer eskf_localizer.launch.py start_ahrs:=false cpu_affinity:=none
```

构建遵循 auto-eagle 的 ROS Jazzy、`package.xml`、`ament_cmake_auto` 约定。
单包验证使用 ROS 和消息依赖的前缀，不 source `auto-eagle/install`。
手写头和两个 C++ 静态库只供包内使用，安装面只保留节点、生成的 ROS 接口、
配置、launch 和原理图。上层已经运行 AHRS 时，launch 用 `start_ahrs:=false`，
避免重复启动 AHRS；默认行为不变。

运行状态从 `/eskf_state` 和 `diagnostics` 读取。初值来自 `/initialpose3d`；
`trigger_node` 仅请求启停定位结果发布，不触发搜索，也不会停止内部滤波。
`set_sensor_modes` 切换观测源，`get_historical_pose` 按时间查询历史位姿，
`relocalize` 是有静止验证的显式复位。先初始化、后激活发布，两者不能互相替代。
实车保留健康诊断，研究 CSV/影子对比默认关闭，开启时只指向新的实验输出路径。

通用 launch 在 `launch/`。装车或回放前核对实际包前缀、加载库、TF/杆臂、话题类型
与 QoS、ROS 时钟、初始化和激活。YAML 中已有车辆 TF 回退，不得未经验证用于其他车辆
或仿真。现有 C++ 用例覆盖初始化、回放、观测和适配器；`test/smoke_*.py` 是隔离
ROS 域的合成输入检查，不是实车精度验收。

代码遵循仓库的 `.clang-format`；格式、目录移动和行为变更请分提交。说明单位、坐标系、
时间来源和状态所有权，避免为每行代码重复写注释。原理图使用可编辑 SVG；实验配置、
轨迹、图表和运行结果仍留研究分支与外置 `eskf_data`。

## 6. 所有权与排查入口

| 层 | 状态所有者 | 调用方向与边界 |
|---|---|---|
| ROS | EskfNode | 接收、FIFO、epoch、参数与发布开关。IMU 独立互斥组，计算与重定位共用互斥组，默认执行器两线程 |
| 适配 | ExtrinsicsManager、各 Adapter | 缓存静态 TF，转换消息及单位。TF 优先，YAML 的 xyz + xyzw 为后备。OutputAdapter 记录实际正式发布 Header |
| 编排 | StateEstimator | 选择后 IMU、启动历史、待融合事件、决策缓存与静止证据。是否已初始化以 replay 已提交时间为准 |
| 策略 | InitializationManager、SensorModeManager | 前者持有初值和 IMU 对齐依据，后者管理模式与 GNSS AUTO 区域 |
| 输入 | ImuInputManager、VelocityInputManager | 双 IMU FIR 与切换、速度观测选择和等待。传感器接收、选中与最终融合是三个不同事件 |
| 健康 | StateMachine、Diagnostics | 前者按最终接受记录、激活和时钟计算状态，后者发布快照。Research tracing 只在配置路径时写文件 |
| 历史 | DelayedReplay、LidarObservationManager | 保留按时间排序的事件和检查点，随重放重新判断观测。OutputPredictor 只维护可选输出分支 |
| 数学 | ImuPropagation、Covariance、EskfFilter、各观测模型 | 在候选状态中传播、线性化、门控及校正。核心不调用 Node、文件系统或 CSV |

锁顺序为节点状态锁再到队列锁。弹出后释放队列锁再执行。1 ms 墙钟定时器每批最多 16 项，每项后检查 3 ms 预算，无法中断单次矩阵重放。2048 项 FIFO 为初值和扫描保留两个位置，不保证过载时的传感器公平性。队列满时看丢弃计数和 `INITIALIZATION_QUEUE_FULL`，排除积压后重新搜索。重定位服务不入 FIFO。

## 7. 初始化、重定位与恢复

```mermaid
flowchart LR
  U[UNINITIALIZED] -->|初值| W[WAITING_IMU]
  W -->|拒绝或超时| U
  W -->|对齐或重放成功| I[INITIALIZED]
  I -->|新鲜绝对观测| T[TRACKING]
  T -->|观测或 IMU 过期| D[DEGRADED]
  D -->|持续丢失| L[LOST]
  L -->|恢复有效观测和传播| T
  T -->|静止重定位成功| I
  I -.发布请求和健康门.-> P[正式输出]
  T -.发布请求和健康门.-> P
```

- 实车 `use_sim_time:=false`。回放使用 `true`，先启动同域 /clock。ROS now 检查发布时间，Header 决定传播，steady 计量排队与等待。调试 CSV 的系统时间只用于追踪。时钟未就绪拒绝初值。仿真时钟停滞 200 ms 后健康判断识别暂停，墙钟超时仍运行。回跳清空输入和冷启动历史，关闭发布。已运行滤波器需重启并重新初始化。
- `map` 零 Header 表示手动当前位姿，负秒、越界纳秒无效。非零 Header 不能晚于 ROS now 或老于 5 s。上游全局初始化使用**发布时刻**，不是冻结扫描时刻。车辆从冻结扫描、搜索到提交必须保持静止。旧接口无法为冷启动证明这一点，详见[上游契约与兼容方案](media/integration.md)。
- 初值先到时最多等 5 s，已有 IMU 时最多等 100 ms，分别沿用结果保鲜和激活新鲜度预算。选中 IMU 接收年龄须在 100 ms 内。200 Hz 下 5 ms 是一周期，领先超过 5 ms 且不超过 IMU 可桥接上限 50 ms 时等待后续 Header。更大领先拒绝。更新的非零结果可替换旧结果。等待不占锁睡眠，失败后发新 Header。历史覆盖时需要速度种子和连续 IMU，缺历史时原有 500 ms 有界对齐规则不变。
- 运行中服务与新初值共用静止门。先检查确认、IMU、速度、运动、结果与扫描时序，成功才重置历史、协方差、速度缓存、预测器及输入代次。失败保留原跟踪。无新扫描先检查调试发布者，旧结果重新搜索，运动后停车也要重新采集。无速度检查 Kistler 状态及轮速来源。IMU 缺口优先由已校准后备桥接，双源失联且历史不可桥接时停车重启，禁止跨缺口强行推进。
- 正式激活要求 INITIALIZED 或 TRACKING、滤波状态有效、IMU 和已接受速度新鲜。首次位置超时从激活计，位置 1 s 降级、3 s 丢失。状态与发布开关独立，下游须检查状态和 Header 年龄。

## 8. 接口与参数速查

下表 R 为 reliable、B 为 best effort，数字为深度。除 TL 表示 transient local 外均为 volatile。服务使用 ROS 默认可靠服务 QoS。相对名受 namespace 影响。

| 生产者 → 消费者 | 接口与 QoS | 时间、参考点、约束 |
|---|---|---|
| Bosch / VectorNav → ESKF | IMU B200 / B100 | 原始 Header，rad/s 与 m/s²，校验设备 frame，旋至车体轴，后备需完成配对 |
| Kistler / 轮速 → ESKF | measurement、status B5，EAV26 轮速及转向 R10 | 传感器平面 m/s，轮速 rad/s 转纵向 m/s。EAV25 兼容模式需原始轮速 B5 和 twist R10 |
| VectorNav / 规划 → ESKF | GPS、planner_s R10 | 经纬度转 ENU 天线位置，AUTO 可按轨迹与里程限制 |
| global_init / 人工 → ESKF | /initialpose3d、/global_init/debug/final_pose R1 TL | map/base_link 初值与扫描时间，分开到达，不能唯一绑定 |
| NDT → ESKF | /localization/ndt_pose R10 | 扫描 Header，map/base_link，异常对角、姿态、时间或 NIS 可拒绝 |
| ESKF → 前端、观察器 | Seed R10，prediction B200，正式里程计及兼容运动 R10 | Seed 和预测先于激活可见。正式里程计为 map/base_link，Header 为物理状态时间 |
| ESKF → 监控 | /eskf_state、diagnostics R10 | 100 ms 墙钟周期。看 state 下 activation、odometry_age_s、clock、clock_rewinds、input_dropped_total，分源看接收超时与最终拒绝原因 |
| 启动脚本 → trigger_node | std_srvs/SetBool | true 持续请求，未初始化返回 false 但保留请求，已初始化可返回等待。false 取消并关闭正式输出，重复调用幂等 |
| 运维 → relocalize | eskf_localizer/Relocalize | 显式静止确认与有效新结果，失败根据 reason 排查 |
| 模式客户端 → set_sensor_modes | eskf_localizer/SetSensorModes | 原子设置 LiDAR 和 GNSS，非法模式拒绝。生产 EKF 的同名服务类型不同 |
| 查询客户端 → get_historical_pose | eskf_localizer/GetHistoricalPose | 按请求 Header 查历史，超窗或缺口失败，不改变当前状态 |

服务类型在 CLI 中使用 `eskf_localizer/srv/...`。未发现现车脚本已调用 ESKF 专用重定位或历史查询。默认 `output.mode=A`、`formal_100hz=true`，按 Header 的 10 ms 槽调度，不承诺实际频率。LiDAR 用 legacy_fixed。GNSS 0 关闭、1 开、2 AUTO。Kistler 和轮速后备默认启用，legacy twist 默认关闭。调整传感器外参、LiDAR 策略及研究路径应重启。研究模式与生产共享编译目标，空路径默认不开文件、不建 Shadow。独占创建失败时换新路径重启，运行中写失败看 stderr。缓冲写满可能同步阻塞，只在隔离验证时启用。

## 9. 两条源码阅读路线

1. IMU 经 `createSubscriptions → ImuAdapter → enqueueImu → processQueuedInputs → onImu → selectImuSource → processSelectedImu`，首次走初始化，后续走 replay 和 propagate，重试待融合事件，最后由 OutputAdapter 转参考点并发布。
2. 扫描经前端 Match 保留 Header，进入 `onLidar → LidarPoseAdapter → StateEstimator::submit → DelayedReplay::ingest`。检查点插入、Joseph 更新、重放后修订历史决策和健康缓存。下一个选中 IMU 产生 Seed。现车 lidar_ndt 默认读取正式里程计，接入独立 Seed 须显式配置并核对唯一发布者。

在独立空闲域运行冒烟，避免与车端同域。启动用例自行创建节点，无需另起 launch。

```bash
export ROS_DOMAIN_ID=167 ESKF_FAULT_TEST_DOMAIN=167 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ESKF_NODE_BINARY="$(ros2 pkg prefix eskf_localizer)/lib/eskf_localizer/eskf_node"
export ESKF_CONFIG="$(ros2 pkg prefix eskf_localizer)/share/eskf_localizer/config/eskf_localizer.yaml"
python3 test/smoke_tf.py
python3 test/smoke_relocalize.py
python3 test/smoke_node.py
```
