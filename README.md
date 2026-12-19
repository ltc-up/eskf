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
[`node_diagnostics.cpp`](src/ros/node_diagnostics.cpp) 管状态、追踪与对照诊断，
[`node_output.cpp`](src/ros/node_output.cpp) 管发布调度。滤波所有权没有因为拆文件而改变。

## 2. 状态、误差和参考点

![状态与坐标变换](media/state_and_frames.svg)

名义状态 `(p, v, R, b_g, b_a)` 的参考点是 **Bosch IMU 原点**；`p,v` 在 map/ENU。
两路原始 IMU 向量先经适配器旋转到与 `base_link` 对齐的滤波体轴；`R` 再将滤波体轴
旋到 map，两个偏置也表达在滤波体轴。15 维误差排列为
`[δp, δv, δθ, δb_g, δb_a]`，姿态是右扰动：`R_true = R · Exp(δθ)`。
请先读 [状态定义](include/eskf_localizer/kalman_filter/eskf_state.hpp)，再看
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
| 健康与诊断 | `/eskf_state` 和节点诊断；区分收到消息、成功融合、能否发布 |

默认 IMU 使用 Bosch，VectorNav 可后备；Kistler/Wheel 依据有效和足够新鲜的速度
观测仲裁。GNSS 默认关闭；启用 AUTO 时，`gnss.auto_region` 由部署配置提供现有车辆的
轨迹范围，设 `enabled: false` 即只按 GNSS 健康条件判定，不使用赛道规则。
连接 Observer 或控制之前，确认同名里程计只有预期发布者。影子接入须独立
重映射输出，不应抢占生产话题。

## 5. 构建、检查与 Review

```bash
W='/media/ltc/新加卷/autoeagle/eskf_build/eskf-workspace'
bash "$W" build
bash "$W" verify
bash "$W" exec ros2 launch eskf_localizer eskf_localizer.launch.py --show-args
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
