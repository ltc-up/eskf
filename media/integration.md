# ESKF 与全局初始化、在线 NDT 的接口核对

上游静态核对使用 `auto-eagle` 的 `dfea8809` 工作目录。下文上游路径从 `auto-eagle/src/a2rl_localization` 起算。部署时还需核对实际安装前缀、参数覆盖、话题重映射和各端 QoS。本文未执行构建、回放或实车验证。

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

## 时钟、排队与兼容改进建议

两线程执行器中，IMU 接收与计算各有互斥组，重定位服务与计算同组。共享 FIFO 按入队顺序处理，容量 2048，普通事件最多占 2046 项，预留两个位置给扫描与初值，控制事件也满时显式报错。1 ms 墙钟定时器每批最多 16 项，每项后检查 3 ms 预算。单项执行可超出预算。仿真暂停期间墙钟定时器仍运行。

1. 保留旧接口，新增不依赖 RViz 的单条初始化结果，携带扫描时间、发布时间、结果标识及位姿。新旧来源应互斥消费，保留原有静止与新鲜度检查。运动初始化需要扫描时刻的历史覆盖或明确拒绝。
2. 已将 IMU 入队 steady 时间传至估计器。速度缓存仍以融合或修订时刻记时，重定位另有 Header 门，积压情况下应进一步验证。ROS 时间用于 Header 同域检查，steady 用于排队与接收间隔。回放时统一时钟源，单独验证暂停、跳时和重启。
3. 在线 NDT 可追加带扫描 Header、后端、扫描序号、收敛状态、迭代数、fitness、是否回退及协方差来源的质量消息。保留原哨兵检查，先验证逐帧关联与统计标定，再评估是否调整 R。
4. 建议回归覆盖双话题逆序、重复及丢失，关闭调试、旧锁存、运动中重试、队列拥塞、重置前后跨代事件，以及 CPU/CUDA 失败帧。检查拒绝原因、状态是否保持及一次成功结果只重置一次。

## 静止条件和时间线

在核对的 global_init 成功发布路径和 mode_ekf_ndt.sh 中，未找到覆盖整个搜索区间的车速与角速率门。冷启动静止是操作条件。调试 PoseStamped 的 Header 对应同步扫描，冻结后执行 BBS 和 NDT 搜索。成功后先请求调试发布，再用 ROS now 给初值打戳。DDS 到达顺序可能不同。ESKF 的 FIFO 记录 steady 入队时间，出队时用 ROS now 判结果年龄，分别用选中 IMU、速度的传感器 Header 判覆盖。实际搜索耗时、发布到接收延迟、接收到计算延迟是三个不同量。

旧接口下，即使搜索超过 5 s，只要发布结果新鲜，冷启动仍可能接收。运行中重定位则会拒绝扫描至发布超过 5 s 的组合。两者都不能把末帧速度为零当作全程静止。建议新版结果增加启动实例 ID、单调搜索序号、扫描 Header、结果发布时间、成功标志、map/base_link 位姿及坐标约定。只有同一结果且从扫描到提交有无缺口的速度和 IMU 静止证据时，才考虑在最新有效 IMU 建零速状态，免去长时间静止重放。证据不足则重新搜索。此方案尚未实现。

NIS 衡量当前预测、残差和所选协方差是否相容。回退到预测附近的解也可能有小 NIS，无法反推出收敛性。已知非收敛统计不能直接解释为同等次数的错误融合。部署前需一起核对点云去畸变参考时刻、后端版本、质量标识和实际 Seed 订阅。
