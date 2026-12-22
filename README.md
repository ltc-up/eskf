# ESKF Localizer

基于 ROS 2 Jazzy 的 15 维误差状态卡尔曼滤波定位模块，融合 IMU、NDT 位姿、Kistler 及轮速观测，提供连续的车辆位姿和速度估计，支持可选 GNSS 融合。

NDT 点云配准由独立前端完成，本模块负责多传感器状态估计，不直接处理点云。

## 1. 系统架构

![ESKF Architecture](media/architecture.svg)

主要功能：

- 15 维误差状态估计与 IMU 状态传播。
- 多传感器异步融合及延迟观测回滚重放。
- Bosch / VectorNav 双 IMU 切换与速度源仲裁。
- 初始化、重定位及定位健康状态管理。
- 独立 NDT Seed 与正式定位输出。
- 兼容现有整车定位接口及 Observer 模块。

## 2. ROS 接口

### 输入

| 数据 | 来源 |
| --- | --- |
| IMU | Bosch / VectorNav |
| 车辆速度 | Kistler / Wheel |
| LiDAR 位姿 | `/localization/ndt_pose` |
| 初始位姿 | `/initialpose3d` |
| GNSS | VectorNav（默认关闭） |

### 输出

| Topic | 说明 |
| --- | --- |
| `/localization/pose_twist_fusion_filter/kinematic_state` | 正式定位里程计 |
| `/localization/eskf/seed_odom` | NDT 配准初值 |
| `/localization/eskf/prediction` | 预测位姿 |
| `/pose`、`/localization/pose_with_covariance` | 兼容位姿接口 |
| `/twist`、`/twist_with_covariance` | 兼容速度接口 |
| `/eskf_state` | 定位健康状态 |
| `/diagnostics` | 运行诊断 |

正式定位输出以 `base_link` 为参考点，位姿表达于 `map` 坐标系，速度表达于 `base_link` 坐标系。

动态 `map → base_link` TF 由整车 Observer 模块发布。

## 3. 配置与运行

配置文件为 [eskf_localizer.yaml](config/eskf_localizer.yaml)。

主要配置包括传感器选择、外参、滤波噪声、观测策略及输出模式。

在 auto-eagle 根目录、ROS 2 Jazzy 环境中按项目流程构建 ESKF 及其依赖：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to eskf_localizer --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

启动节点：

```bash
ros2 launch eskf_localizer eskf_localizer.launch.py
```

若上层已启动 AHRS：

```bash
ros2 launch eskf_localizer eskf_localizer.launch.py start_ahrs:=false
```

节点接收 `/initialpose3d` 完成初始化，通过 `trigger_node` 服务请求激活正式定位输出。

整车专用入口启动后，在 Global Init 成功且保持车辆静止的条件下，从 auto-eagle 根目录执行：

```bash
bash script/mode-eskf-ndt.sh
```

该脚本检查整车话题与服务，不用于仅启动了一个 ESKF 节点的调试环境。

实车使用 `use_sim_time:=false`，回放使用 `use_sim_time:=true`。

整车隔离启动使用 `ros2 launch ./script/eskf-ndt.launch.py`，随后启动 Global Init。
初始化后运行模式脚本。启动条件和服务行为见集成说明。

整车启动、话题重映射及独立构建方法见[集成说明](media/integration.md)。

## 4. 代码结构

| 目录 | 职责 |
| --- | --- |
| `src/ros/` | ROS 节点、消息调度与发布 |
| `src/adapters/` | 消息转换、外参与坐标变换 |
| `src/estimation/` | 状态编排与延迟重放 |
| `src/manager/` | 初始化、输入源选择、观测策略与健康状态 |
| `src/kalman_filter/` | 状态传播、误差注入与协方差更新 |
| `src/measurements/` | 传感器观测模型 |
| `config/` | 参数配置 |
| `launch/` | 启动文件 |
| `test/` | 单元测试与隔离 ROS 冒烟用例 |

手写 C++ 头文件位于 `include/eskf_localizer/`，与 `src/` 的功能分层对应，
仅供包内编译和测试。安装产物包含节点、配置、启动文件、说明材料和生成的 ROS 服务，
不安装手写头或私有静态库。下游通过 ROS 接口集成，不链接 ESKF 内部实现。

## 5. 测试

```bash
colcon test --packages-select eskf_localizer
colcon test-result --verbose
```

测试覆盖状态传播、观测更新、初始化、延迟重放及 ROS 接口。
测试前加载对应工作区环境。隔离 ROS 冒烟方法见集成说明。

## 6. 相关文档

- [整车集成与接口说明](media/integration.md)
- [算法与内部设计](media/design.md)

当前版本用于工程集成与影子运行，实车正式接管须通过整车定位验收。

### FA25 mode B (radar.enabled defaults to false)

`radar.enabled=false` preserves all original behavior. Enable only for isolated
validation; no production acceptance is claimed. Four unique PointCloud2 frames
are synchronized within 5 ms, transformed using /tf_static only, and fit robustly
from the signed Doppler of static-scene returns. Radar vx is solely a motion
guard; **only base_link vy is fused** at the group latest physical Header. The
existing Wheel and Kistler longitudinal arbitration is unchanged. Valid Kistler
lateral updates retain priority (also on delayed replay); missing, stale,
ambiguous or poorly conditioned radar observations produce no extra update. The
fixed provisional lateral sigma is 0.1 m/s. High-speed radar fusion is not
implemented and simultaneous NHC is forbidden.

### FA26 low-speed research

With Radar explicitly enabled, startup parameter `radar.mode` selects B (default),
C (Wheel + Radar x), D (Wheel + Radar xy), E (hold Wheel updates for up to
100 ms after accepted Radar xy), or F (independent quality selection,
`radar.axes` bit mask x=1, y=2). Leave Radar disabled for A. In C–F an
independent four-origin planar Doppler fit estimates rear-axle x/y and yaw
rate. Only selected velocities enter one delayed Joseph update. Healthy
Kistler retains priority. E still requires raw wheel evidence.
`radar.corrected_m0` instead uses FA25's 3D fit with frozen-inlier rate
sensitivity during replay. No branch applies a stationary constraint.

All new limits are experimental. See `RadarPolicy` and `RadarFitOptions`
for units and defaults. The entry/exit and axis caps refer to horizontal
speed (m/s). The fixed covariance uses `radar.sx`, `radar.lateral_stddev_mps`
and `radar.rho`. Optional `radar.add_fit` adds the planar marginal and
`radar.gyro_std` models instantaneous angular-rate noise (rad/s).
Test-only tools in `test/fa26` extract original messages, export M0/M1/M2
diagnostics, and extend the FA25 frozen replay. They are never installed.
