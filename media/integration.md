# ESKF 与全局初始化、在线 NDT 的接口核对

## 实车配置的隔离启动

以下命令在 auto-eagle 根目录执行。使用项目原构建流程及同一安装前缀。
先确认独立 ROS 域只接入所需传感器、实车静态 TF 和地图，控制端与生产 DDS 域隔离。
检查 Global Init 和 lidar_ndt 的实际部署 YAML 指向同一 ENU 地图，使用实车时间，
`use_common: false`，Global Init 保留 `rviz_debug: true`。不要使用带回放覆盖的工作目录直接装车。

```bash
source install/setup.bash
ros2 pkg prefix eskf_localizer
ros2 pkg prefix base_observer
ros2 interface show eskf_localizer/srv/SetSensorModes
ros2 launch ./script/eskf-ndt.launch.py
# 同环境的第二个终端，保持车辆从采集到提交全程静止
ros2 run global_init global_init
# 初始化成功后在第三个同环境终端执行
bash script/mode-eskf-ndt.sh
```

专用 launch 启动一次 AHRS、ESKF、lidar_deskew 两个节点、一个 lidar_ndt 组件和一个
`single_odometry:=true` 的 Observer。不要叠加原 Localization 窗口、EKF、Converter、
lidar_ndt_v1 或第二套去畸变。动态 `map → base_link` 仅由 Observer 发布。启动预览默认关闭。
上层已提供 AHRS 时分开启动各组件并给独立 ESKF launch 传 `start_ahrs:=false`。
共享工程的默认 bootstrap 仍启动原 EKF 与 lidar_ndt_v1。原脚本和生产 YAML 无需变更。

仅 NDT 组件将原里程计名 remap 为 `/localization/eskf/seed_odom`。其 EKFCallback 接收
Odometry，按扫描时间选近邻作为初值。Observer 仍订阅正式 kinematic_state。核查
`ros2 topic info -v` 的 Seed、正式里程计和 ndt_pose，前两者应各仅有 eskf_localizer
发布，第三者仅有 ndt_node 发布。检查 /tf 变换的实际 parent/child，不能仅统计总线发布者。

脚本沿用车队 AHRS 初始航向 7° ENU，现场须确认适用。它检查相关话题和服务类型，再调用
AHRS、ESKF SetSensorModes 和 SetBool。确认 TRACKING、已激活、时钟运行、LiDAR 开启、
GNSS 关闭且正式消息年龄在 0 至 0.5 s 之间后，才选 Observer 的 use_ekf。
这是一次启动检查。失败返回非零，已完成的服务调用不会自动回滚，激活请求可能仍在等待。
需取消时在本隔离域执行 `ros2 service call /trigger_node std_srvs/srv/SetBool '{data: false}'`。
保留 global_init 以支持人工重试。切换模式前只停止本次启动的进程。

## 消费者有效性契约

| 信号 | 含义与处理 |
|---|---|
| initialized | 已存在提交状态。冷启动和等待 IMU 阶段没有可用后验。 |
| publication_active | 正式输出门已开。过滤器运行、发布请求和实际放行分别记录。 |
| INITIALIZED | 已有初值，可能还没有成功融合的位置观测。允许内部反馈。 |
| TRACKING | 已启用的绝对位置源有新鲜接受记录，传播未降级。无误差界或连续收敛保证。 |
| DEGRADED | 位置约 1 s 未更新、IMU 传播超过 100 ms 或双源不可用等。检查分源和时钟，不能只看频率。 |
| LOST | 位置或传播约 3 s 超时。已有发布门可保持开启。正式位姿、速度、预测与 Seed 仅供诊断、内部推算与恢复，不作为有效车辆状态。缺 IMU 时不保证持续推进。 |
| 恢复 | 新观测被接受且传播正常即可回 TRACKING。恢复时仍须独立确认位置一致性。静止复位后须按新 epoch 重新判断。 |

消费者须同时监控 /eskf_state、/diagnostics 中 eskf_localizer/state 的时钟、激活、丢弃、
odometry_age_s 和实际 Header，状态或诊断中断也不能视作健康。Observer 的输入检查不订阅
/eskf_state，SC_OK_LIDAR 不能替代定位有效性。影子运行期间不连接控制。
时间回跳会清队列并关闭发布，已初始化节点须重启再初始化。

正式分支只提供原 A 路径和既有 ROS 正式接口，不提供 B/C 候选、第二套估计器或研究 CSV。
实车影子验证录 ROS 包，保留正式里程计、Seed、NDT、`/eskf_state`、`/diagnostics`
与所需传感器和 TF。需要生成全量 CSV 或重跑 B/C 时，用本地
`archive/eskf-rc-research` 分支回放。正式节点会拒绝旧 YAML 中的
`research.*`、`output.mode` 和 `topics.output_candidate*`。

## 启动与调用方

`launch/eskf_localizer.launch.py` 启动独立 `eskf_node`，可选启动 `a2rl_ahrs/ahrs_node`。全局初始化、在线 NDT、TF 和传感器由外部提供。初始位姿与在线位姿使用配置中的绝对话题，节点命名空间不会自动隔离它们。

`auto-eagle/script/mode_ekf_ndt.sh` 会停止 global_init，并以旧 `ekf_localizer/srv/SetSensorModes` 调用 `/set_sensor_modes`。ESKF 的同名相对服务使用 `eskf_localizer/srv/SetSensorModes` 和 `use_lidar_pose`、`use_gnss`。切换前应确认服务类型、命名空间及调用方，并保留后续重定位所需的 global_init 发布者。停止发布者后，新订阅者不能依赖其 transient-local 历史。

## 全局初始化的两个时间

在 `global_init/src/global_init_state.cpp` 的成功路径中，先调用 `publishDebugVisualization`，再调用 `publishInitPose`。对应实现见 `global_init_publication.cpp` 和 `global_init_node.cpp`。两路均使用 reliable、transient-local、深度 1。

| 话题 | 类型与 Header | 用途 |
| --- | --- | --- |
| `/initialpose3d` | PoseWithCovarianceStamped，节点发布时的 ROS 时间 | ENU 下的 map → base_link，协方差按行排列。另发的无 Header Pose 使用 NED，不能混用 |
| `/global_init/debug/final_pose` | PoseStamped，同步扫描时间 | 仅在 `rviz_debug` 开启时创建。ESKF 仅记录递增的扫描时间 |

**首次初始化。** `src/ros/eskf_node.cpp` 对非零 Header 拒绝未来值及超过 5 秒的结果。零时间表示人工指定当前位姿，仅限尚未初始化时使用。ROS 时钟未启动时应避免生成零时间结果。`InitializationManager::resolveTiming` 以所选 IMU 为基准，±5 ms 内按当前处理，领先 5 至 50 ms 时由估计器保留等待，超过 50 ms 拒绝。历史覆盖时从位姿 Header 回放，否则最多允许 500 ms 对齐。状态使用内部初始协方差和 IMU 杆臂。这里对齐的是发布时刻，扫描至发布期间的移动没有得到补偿。首次初始化不要求调试话题或全程静止证据。

**已初始化后的重试。** 新的非零位姿走 `resetToPose`，手动 Relocalize 服务也调用同一路径。自动路径传入静止确认，服务使用请求字段。两者都执行 `StateEstimator::relocalize` 的传感器检查。IMU 与速度新鲜窗口为 100 ms，纵向速度及可用的近期横向速度分量各不得超过 0.2 m/s，角速度模不得超过 0.05 rad/s。还检查静止起点、传感器时间覆盖、新扫描及新发布结果。扫描到发布、发布到当前分别限 5 秒。成功时以最新 IMU 时间和零速度重置，递增输入代次并清空队列。

**已知关联风险。** 关闭 RViz 调试会使重定位缺少新扫描。两个 DDS 写入没有跨话题顺序保证。位姿先到时可能直接返回 `NO_NEW_GLOBAL_INIT_SCAN_RESULT`，迟到的扫描不会自动触发重试。若已有未消费的近期扫描，也可能误配。服务传入的位姿同样未按结果标识与扫描绑定。

## 在线 NDT 的质量语义

`lidar_ndt/src/ndt_component_node.cpp` 将输入点云 Header 原样用于 `/localization/ndt_pose`。匹配策略见 `lidar_ndt/include/lidar_ndt/measurement_policy.h`。

- CPU 要求收敛且 fitness 有限。位置对角取 fitness，角度对角取其一半。
- CUDA 要求候选有效、最终变换有限、原生协方差可用。启用且有限的 PCL fitness 先取至少 1e-5，再按 CPU 公式填充。其余情况用原生矩阵。
- 匹配无效时仍可能发布当前 EKF 位姿，位置与角度对角分别为 100 和 50。`src/adapters/lidar_pose_adapter.cpp` 拒绝任何非有限、非正或达到对应上限的对角值。输入矩阵仅用于溯源，不能直接当作观测噪声 R。
- score、probability 等调试量仅在有效且开启 RViz 调试时发布，Float32 无 Header，不能按最近到达值关联帧。以上策略针对 `lidar_ndt`，部署 `lidar_ndt_v1` 时需单独核对。

## 时钟与运行排查

仿真暂停时墙钟定时器仍运行。检查 /clock 是否推进，区分接收超时与融合拒绝。
时钟回跳关闭正式发布，已初始化节点需重启并重新初始化。
队列满时检查 input_dropped_total 和初始化拒绝原因，排除积压后重新搜索。
重定位要求静止证据及新扫描与新位姿，失败后查看服务 reason。

冷启动时 global_init 发布的初值 Header 为发布时间，调试位姿 Header 为扫描时间。
两路 DDS 消息可能乱序。冷启动无法证明整个搜索期间静止，须由现场保证。
运行中重定位还检查扫描到发布及发布到当前的时间窗口。

## ROS 接口与 QoS

下表 R 为 reliable、B 为 best effort，数字为深度。除 TL 表示 transient local 外均为 volatile。服务使用 ROS 默认可靠服务 QoS。相对名受 namespace 影响。

| 生产者 → 消费者 | 接口与 QoS | 时间、参考点、约束 |
|---|---|---|
| Bosch / VectorNav → ESKF | IMU B200 / B100 | 原始 Header，rad/s 与 m/s²，校验设备 frame，旋至车体轴，后备需完成配对 |
| Kistler / 轮速 → ESKF | measurement、status B5，EAV26 轮速及转向 R10 | 传感器平面 m/s，轮速 rad/s 转纵向 m/s。EAV25 兼容模式需原始轮速 B5 和 twist R10 |
| VectorNav / 规划 → ESKF | GPS、planner_s R10 | 经纬度转 ENU 天线位置，AUTO 可按轨迹与里程限制 |
| global_init / 人工 → ESKF | /initialpose3d、/global_init/debug/final_pose R1 TL | map/base_link 初值与扫描时间，分开到达，不能唯一绑定 |
| NDT → ESKF | /localization/ndt_pose R10 | 扫描 Header，map/base_link，异常对角、姿态、时间或 NIS 可拒绝 |
| ESKF → 前端、观察器 | Seed R10，prediction B200，正式里程计 R10 | Seed 和预测先于激活可见。正式里程计为 map/base_link，Header 为物理状态时间 |
| ESKF → 兼容消费者 | /pose、/localization/pose_with_covariance、/twist、/twist_with_covariance R1；辅助加速度和速度 R10 | 正式兼容话题使用同一快照；辅助输出保留传感器时间 |
| ESKF → 监控 | /eskf_state、diagnostics R10 | 100 ms 墙钟周期。看 state 下 activation、odometry_age_s、clock、clock_rewinds、input_dropped_total，分源看接收超时与最终拒绝原因 |
| 启动脚本 → trigger_node | std_srvs/SetBool | true 持续请求，未初始化返回 false 但保留请求，已初始化可返回等待。false 取消并关闭正式输出，重复调用幂等 |
| 运维 → relocalize | eskf_localizer/Relocalize | 显式静止确认与有效新结果，失败根据 reason 排查 |
| 模式客户端 → set_sensor_modes | eskf_localizer/SetSensorModes | 原子设置 LiDAR 和 GNSS，非法模式拒绝。生产 EKF 的同名服务类型不同 |
| 查询客户端 → get_historical_pose | eskf_localizer/GetHistoricalPose | 按请求 Header 查历史，超窗或缺口失败，不改变当前状态 |


默认 YAML 使用 `output.formal_100hz: true`，按 10 ms Header 槽调度，实际频率取决于输入。
GNSS 模式 0 关闭、1 开启、2 AUTO。AUTO 的轨迹范围由 gnss.auto_region 配置，
关闭该区域限制时仍检查 GNSS 健康。Kistler 与轮速后备默认启用，legacy wheel twist 默认关闭。

## 配置与运行排查

配置文件为 [eskf_localizer.yaml](../config/eskf_localizer.yaml)。核对 topics、外参、传感器选择及噪声参数。
传感器外参由车辆 URDF 的 `robot_state_publisher` 或约定的静态发布器提供，
沿 `base_link` 到传感器的固定 TF 链查询。Observer 只发布动态 `map → base_link`，
ESKF 不广播这条边，也不发布静态外参。启动时优先取有效 TF；每个外参短等待后仍未获得
可用链时，使用经校验的 YAML 回退（平移 xyz，旋转 xyzw）。已解析的来源会缓存，
晚到的 TF 不会自动替换，改标定后应重启。TF/YAML 超过 2 cm 或约 1° 冲突会记录错误，
但仍用 TF；部署应先核实实际车型及外参来源，再开始定位。外参、话题和观测策略是启动只读参数，
须改配置后重启；明确支持的传感器模式仍可在线切换。
动态 map → base_link 由 Observer 发布，静态外参由整车 TF 提供。
Seed 与正式里程计来自同一滤波器，Header 表示状态时间，同戳重传播可能产生不同版本。
预测位姿可在正式发布前可见。兼容滤波速度与正式里程计同戳，辅助加速度和速度保留传感器时间。

实车使用 use_sim_time:=false。回放先提供同域 /clock，隔离正式定位话题及动态 TF。
ROS 时间用于检查 Header，单调时钟用于接收和排队超时。暂停时墙钟定时器仍运行。
初始化等待 IMU 覆盖，零 Header 表示冷启动当前位姿。非零初值须为 map/base_link，
发布时间距当前不超过 5 s。车辆从全局扫描到提交须保持静止。

重定位需静止确认、近期有效速度及 IMU、新扫描和新位姿。失败时查看服务 reason 和诊断，
检查 /global_init/debug/final_pose 是否由 rviz_debug 启用。两个初始位姿相关话题分别到达，
现有接口无法保证唯一配对。首次初始化成功后通过 trigger_node 请求正式发布。
若未激活，检查 activation_wait_reason、速度接受记录和 IMU 新鲜度。
若状态降级或 LOST，检查分源接收、拒绝原因、时钟与 odometry_age_s。
NDT 初值应订阅 Seed，旧 EKF 模式可继续使用正式里程计。用 ros2 topic info -v
核对实际端点与 QoS。NIS 通过不能证明 NDT 收敛，需核对前端质量和扫描时间。

服务切换使用 eskf_localizer/srv/SetSensorModes。旧 mode_ekf_ndt.sh 使用旧 EKF 服务类型并停止
global_init。ESKF 模式使用 mode-eskf-ndt.sh，保留 global_init 以便重试。
影子运行须隔离控制和生产输出，核查实际发布者、TF、地图及传感器配置。
正式接管需要整车定位验收。

## 隔离 ROS 冒烟

在源码包目录加载已构建的工作区，选用空闲 ROS 域。以下用例自行启动节点。

```bash
export ROS_DOMAIN_ID=167 ESKF_FAULT_TEST_DOMAIN=167 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ESKF_NODE_BINARY="$(ros2 pkg prefix eskf_localizer)/lib/eskf_localizer/eskf_node"
export ESKF_CONFIG="$(ros2 pkg prefix eskf_localizer)/share/eskf_localizer/config/eskf_localizer.yaml"
python3 test/smoke_tf.py
python3 test/smoke_relocalize.py
python3 test/smoke_node.py
```

合成输入用于接口和状态流程检查。实车精度与接管资格需整车验收。
