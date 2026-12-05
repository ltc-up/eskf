# lidar_ndt

A2RL 自动驾驶定位中的实时 LiDAR NDT 定位模块。模块接收融合点云和 EKF/Common 初值，使用 CPU NDT-OMP 或 CUDA NDT 与局部地图匹配，输出带协方差的 NDT 位姿供 EKF 融合。

## 目录描述

```text
lidar_ndt/
├── config/                 # 运行参数与 RViz 配置
├── include/lidar_ndt/      # 节点、局部地图、registration、测量策略和 profiling 接口
├── launch/                 # 独立组件容器启动文件
├── src/                    # NDTComponent、NDTProcess、registration 与地图管理实现
├── test/                   # 测量 gate / covariance 回归测试
├── CMakeLists.txt
├── package.xml
└── readme.md
```

核心对象：

- `NDTComponent`：ROS 2 component，负责订阅、latest-only LiDAR handoff、匹配线程、位姿发布与诊断。
- `NDTProcess`：点云预处理和 CPU/CUDA backend 调度。
- `NdtRegistration`：CPU NDT-OMP 与 CUDA matcher 的统一 registration 接口。
- `LocalMapManager`：后台维护 immutable local-map snapshot，匹配线程读取一致快照。
- `measurement_policy`：保持 CUDA 原生 measurement gate，并选择 EKF-facing covariance。
- `runtime_profiling`：可选异步 CSV 诊断，不参与匹配结果判定。

## 系统架构

```text
NDTComponent (ROS 2 编排)
  ├─ FusionLidarCallback ─► LatestLidarMailbox (latest-only)
  ├─ persistent ndt_match
  │    ├─ prepareFrameContext ─► seed + immutable LocalMapSnapshot
  │    ├─ runJoinedFrameWorker ─► short-lived ndt_frame
  │    │    └─ executeFrame ─► fromROSMsg ─► preprocessPointCloud
  │    │         └─ NdtRegistration ─┬─ CPU: pclomp NDT-OMP + target cache
  │    │                              └─ CUDA: ndt_gpu_matcher
  │    └─ join ─► finalizeFrame ─► measurement policy ─► publish
  ├─ LocalMapManager ─────► SparseGridMapStorage ─► LocalMapSnapshot
  └─ RuntimeProfilingWriter ─► CSV (enable_profiling only)

独立小模块：
  common.{h,cpp}         日志/spdlog/printColor
  point_types.h          LidarPointType
  cpu_ndt_measurement.h   CPU gate 与 fitness pseudo covariance
  measurement_policy.h  CUDA gate 与 native/pcl-fit covariance 选择
  enu2lla.hpp            坐标转换
```

匹配线程与局部地图线程分离。CUDA backend 使用持久化全局 Gaussian target 和 active region；CPU backend 使用当前 snapshot cloud。两条 backend 共用既有 source preprocessing、seed 和局部地图语义。

## 正式运行配置

YAML 是节点运行参数来源。source 使用 CropBox X `[-100,100]`、Y `[-35,35]`、Z `[1,15]`，VoxelGrid leaf `0.8`，RandomSample 上限 `5000`，NDT resolution `1.5`。默认关闭 `rviz_debug`、`debug_output` 和 `enable_profiling`。

`lidar_node.launch.py` 仅在该 `component_container_mt` 的启动环境中设置 `GOMP_SPINCOUNT=100`，限制短 OpenMP region 之间的 libgomp active spinning；不改变 NDT team size 或 registration computation。该进程同时容纳 NDT 与 fusion，因此进程内两者共享该环境。不会修改 shell、用户或系统环境。

`audit/` 中的报告是历史记录，不代表当前实现，也不参与编译或安装。生命周期测试保留用于回归核对；正式构建默认关闭 `BUILD_NDT_TESTS`，不运行研究 benchmark、capture/replay 或 CPU instrumentation。

## 编译

CUDA production build：

```bash
cd <workspace>
colcon build \
  --packages-select ndt_gpu_matcher lidar_ndt \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON -DBUILD_TESTING=OFF
```

CPU-only build：

```bash
cd <workspace>
colcon build \
  --packages-select lidar_ndt \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=OFF -DBUILD_TESTING=OFF
```

测试 build：

```bash
cd <workspace>
colcon build \
  --packages-select ndt_gpu_matcher lidar_ndt \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON \
  -DBUILD_TESTING=ON -DBUILD_NDT_TESTS=ON
colcon test --packages-select ndt_gpu_matcher lidar_ndt
colcon test-result --verbose
```

## 单独运行流程

安装并 source workspace 后，可以运行 component executable：

```bash
source <workspace>/install/setup.bash
ros2 run lidar_ndt lidar_ndt_node
```

项目提供的独立 launch 同时启动 `lidar_ndt` 与 `lidar_fusion_undistorition` component：

```bash
ros2 launch lidar_ndt lidar_node.launch.py
```

运行前确认 `config/lidar_ndt_param.yaml` 中地图路径、输入话题、frame 和 backend 与车辆环境一致。

## CPU/CUDA backend

- `use_gpu_ndt: false`：使用 NDT-OMP；输出 CPU fitness 形状的伪协方差。
- `use_gpu_ndt: true`：使用 `ndt_gpu_matcher`；`measurement_valid` 仅由 `candidate_valid`、finite final transform 和可用 native covariance 决定。
- CUDA 的 `match_score` 与 native covariance 保留原生语义，供 reliability、observability 和诊断使用。
- `leaf_size` 是 source/global-map VoxelGrid 降采样尺寸；`resolution` 是 NDT voxel 分辨率，二者不是同一个参数。

## pcl_fit covariance

`cuda_ndt_enable_pcl_fit_score: true` 时，CUDA final pose 确定后在 GPU 上对 downsampled raw target 计算 bounded expanding-shell 1NN 平方距离均值。该指标只选择 EKF-facing covariance，不改变 optimizer、pose、convergence、success 或 measurement gate。

对 finite `pcl_fit_score`，令 `f = max(pcl_fit_score, 1e-5)`，发布协方差对角线为 `[f, f, f, 0.5f, 0.5f, 0.5f]`，非对角元为零。score 非 finite 时位姿仍按原 CUDA gate 接受，并显式回退 native CUDA covariance。`pcl_fit_score_complete`、miss 和 max-shell hit 均为 diagnostics-only。

关闭该功能时不构建 raw-point index、不运行 pcl-fit kernel，输出保持 native CUDA covariance baseline。

## 参数文件说明

参数位于 `config/lidar_ndt_param.yaml`，主要分组如下：

- 地图：`pcd_path`、地图原点、`grid_cell_size`。
- source preprocessing：`leaf_size`、裁剪范围、`downsample_keep_num`。
- local map：`use_cylinder_filter`、box/cylinder 尺寸、`map_update_threshold`。
- NDT common：`resolution`、`max_iteration`、line-search 参数。
- CPU NDT-OMP：`epsilon`、`step_size`。线程数按 OLD 在 backend 构造时读取 `omp_get_max_threads()`；CropBox/Cylinder 使用默认 OpenMP team，debug transform 使用全局 `omp_num_threads = min(16, omp_get_max_threads())` 的 setter。
- CUDA NDT：`use_gpu_ndt`、`relative_objective_epsilon`、`cuda_ndt_covariance_scale`。
- pcl-fit：`cuda_ndt_enable_pcl_fit_score`、`cuda_ndt_pcl_fit_max_shell`。
- seed：`use_common`、EKF/Common topic、frame 与外参。
- profiling/debug：`enable_profiling`、`rviz_debug`、`debug_output`。
- topics/frames：`fusion_lidar_topic`、输出 pose topic、`pc_map_frame`。

production 配置启用 CUDA 和 pcl-fit，shell depth 为 6；不要在 cleanup 或现场排障时把 `leaf_size` 当成 NDT `resolution` 调整。

## Runtime profiling

`enable_profiling` 默认关闭。启用后，节点通过 bounded queue 和后台线程将 CSV 写入 package 的 `log/` 目录；匹配热路径不主动 flush 文件。CSV 只保留实际赋值的 source/target、seed、frame interval、drop count、pose correction、matching timing、native score、pcl-fit complete/miss/max-shell hit、raw index size 和最终输出 covariance。

```yaml
enable_profiling: true
```

profiling 用于短时实车诊断和回归取证，不建议在比赛正式运行时长期打开。队列满时记录会被丢弃并由 `profiling_dropped_records` 统计，不阻塞匹配线程。

## 可视化调试

设置 `rviz_debug: true` 后，节点额外发布：

- `/localization/ndt_iteration`
- `/localization/ndt_matching_time`
- `/localization/ndt_score`
- `/localization/ndt_probability`
- `/localization/ndt_velocity`
- `/localization/ndt_preprocess_time`
- `/localization/Local_Point_Cloud_Map`
- `/localization/Merged_Lidar_Scan`

最终前缀来自 `ndt_process_pose_with_covariance_topic_name` 的父路径。点云使用 `pc_map_frame`。

## 常见调试方法

1. 确认融合点云、seed 和地图 frame 时间戳连续。
2. 开启 `rviz_debug` 检查 source 与 local-map snapshot 空间关系。
3. 短时开启 profiling，对比 `matching_total_ms`、`match_score`、`pcl_fit_score`、miss ratio 和输出 covariance。
4. CUDA 位姿成功但 pcl-fit 非 finite 时，检查 warning 和 native covariance fallback；不要把 pcl-fit diagnostics 当作 NDT convergence。
5. backend parity 问题优先固定同一 source、target、seed 和 final pose，再比较 evaluator。

## 测试 / 工具

- `test/test_cpu_measurement_policy.cpp` 覆盖 finite+converged、non-finite 和 not-converged，锁定 CPU gate 与 covariance 形状。
- `test/test_cuda_measurement_policy.cpp` 覆盖 pcl-fit OFF、complete、incomplete finite 和 non-finite fallback，保证 pcl-fit diagnostics 不进入 measurement gate。
- GPU 数学和 raw-NN 测试位于 `ndt_gpu_matcher/test/`。

## 节点上下游说明

### 上游输入

| 话题名称 | 消息类型 | 简单说明 |
| --- | --- | --- |
| `/sensor/lidar_fusion/points` | `sensor_msgs/msg/PointCloud2` | 融合 LiDAR source，实际名称由 `fusion_lidar_topic` 配置 |
| `/localization/pose_twist_fusion_filter/kinematic_state` | `nav_msgs/msg/Odometry` | 默认 EKF seed，名称由 `ekf_topic_name` 配置 |
| `/vectornav/raw/common` | `vectornav_msgs/msg/CommonGroup` | `use_common=true` 时的位置/姿态先验 |
| TF | `tf2` | base 与 position-prior frame 的静态偏移，YAML 提供 fallback |

### 下游输出

| 话题名称 | 消息类型 | 简单说明 |
| --- | --- | --- |
| `/localization/ndt_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | NDT 位姿及 EKF-facing covariance |
| `/localization/ndt_*` | `std_msgs/msg/Float32` | `rviz_debug=true` 时的迭代、耗时、score、概率和速度诊断 |
| `/localization/Local_Point_Cloud_Map` | `sensor_msgs/msg/PointCloud2` | 当前 local-map snapshot，仅 debug |
| `/localization/Merged_Lidar_Scan` | `sensor_msgs/msg/PointCloud2` | 当前匹配 source，仅 debug |
