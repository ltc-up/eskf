# I5-Final 工程收尾与 I6 对照准备

日期：2026-11-22。分支：`eskf_test`。本报告对应正式工作区 `/home/ltc/flyagle/auto-eagle`。

## 结论

- I5 正常闭环基线继续采用双线程 Executor、轻量接收回调、单一互斥计算组和 1 ms 周期队列处理。既有 917.804 s 全包结果仍见 [i5_full_917/REPORT.md](/home/ltc/flyagle/data/rosbag/loop44/i5_full_917/REPORT.md)。本轮只改 relocalize/epoch 控制，不改正常传播、观测更新、Q/R、门控、Deskew 或 NDT 路径，因此未重复正常全包回归。
- I5-Final 补充将正常操作收敛到已有 global_init retry：首次成功 `/initialpose3d` 初始化；运行中按 Enter 重新搜索，成功结果在满足有效静止证据时自动建立新 epoch。初始化 Header 不再要求与 IMU/committed 前沿 ±25 ms 对齐。
- I6 的模型/执行架构审查已完成，但公平的定位精度 A/B **尚未完成**。Loop44/loop35 现有数据没有满足 1–3 分钟的有效静止段；I5 只有约 2 Hz 位姿采样，没有可追溯的逐 LiDAR NDT 观测全序列；Loop44 又是 EAV25，生产 converter 的轮速来源必须先核实。当前证据不足以给出 ESKF 精度收益数值或静止航向漂移结论。

## 本轮代码变更与边界

1. 当前 global_init 仅在 BBS 与 NDT 均成功后发布 `/initialpose3d`；其 pose Header 是发布时的 ROS `now()`。其 transient-local latch 可供启动初始化，但运行中重复 Header 不会重置状态。新结果还必须对应一个更新的 `/global_init/debug/final_pose` 扫描 Header。
2. 将 25 ms pose/IMU 与 pose/committed 对齐约束移除。保留原始 pose Header：必须为正、非未来、最多旧 5 s，且晚于上次已处理初值。5 s 上限依据实际成功 BBS/NDT 总耗时 1.81–2.17 s 设置，约为实测最大值的 2.3 倍；global_init 输出 Header 本身仍是完成发布时刻。
3. 本次速度源收敛后，静止判断使用正常融合已选中的互斥纵向 `vx`（低速 Wheel、高速有效 Kistler），并要求所选 IMU 角速度不超过 0.05 rad/s；新鲜、有效 Kistler `vy` 作为额外横向运动否决。缺少或无效速度绝不映射为零；新鲜 Wheel `vx` 本身可提供纵向静止证据。连续低运动证据仍需覆盖 global_init 扫描到提交，传感器接收年龄与 Header 时间差最多 100 ms。
4. 重置名义状态以最新处理的真实选中 IMU Header 建立 epoch，pose Header 不改写为滤波时间。LOST 后恢复 IMU 还必须晚于旧 committed 时间。重置原子递增输入 epoch，清除旧 IMU 队列、pending 观测及旧健康新鲜度；正常 15D 传播、观测、Q/R、门控不变。
5. 运行中全局重试复用 global_init 已有 Enter 操作与成功 `/initialpose3d` 发布，不再依赖用户手填位姿或对齐 IMU 时间。既有显式 `/relocalize` 服务保留兼容，但受同样静止、扫描结果、Header 与 epoch 检查。实现位于 [`eskf_node.cpp`](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/eskf_node.cpp) 与 [`eskf_node.hpp`](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/include/eskf_localizer/eskf_node.hpp)。

短缺口传播仍使用现有方法：核心最大数值步长 25 ms，DelayedReplay 仅对不超过 50 ms 的短缺口分步保持上一有效 IMU；更长间隔拒绝继续传播并按 committed Header 年龄降级/LOST。此次没有加入长缺口冻结、时间重锚或有限恒速模型。

## 执行与状态模型对照

| 系统 | Executor / Callback Group | 状态写入与输入时序 | 短暂 IMU 缺失含义 |
|---|---|---|---|
| 生产 6D EKF | 10 线程 MTE。timer、pose、twist、NDT、LIO 各自 MutuallyExclusive；初始化、planner 和 service 在默认组。pose/twist 队列各有短 mutex。 | 唯一 100 Hz timer 推进 6D 状态并消费观测队列；观测按 Header 对延迟状态更新。15 个扩展步约 150 ms。 | EKF 状态按恒速/恒角速度模型独立预测，不依赖每个 IMU 样本直接传播；因此传感器短暂没到不会停止预测。队列仍能吸收有限延迟观测。见 `ekf_localizer/src/ekf_localizer.cpp`、`src/ekf_module.cpp`、`src/state_transition.cpp`。 |
| `ekf_converter` | 6 线程 MTE，但其订阅和 10 ms/1 s timer 均未显式分组，落在默认 MutuallyExclusive 组，节点内实际串行。 | Bosch/VN/AHRS/Kistler/wheel 回调只更新缓存；100 Hz timer 发布当前转换 twist/acc。用 `steady_clock` 检查 Bosch 收样年龄，超过 50 ms 转用缓存的 VN IMU，否则继续持有最近 Bosch；输出仍沿用传感器 Header。 | `ekf_converter` 通过缓存和 100 Hz 发布维持运动输入；真正让 EKF 跨短 gap 继续工作的核心仍是独立的恒速状态预测。converter 并没有保证旧 IMU 数据因此变新，也没有无限外推保障。见 `ekf_converter/src/ekf_converter.cpp` 的 `bosch_imu_callback`、`twist_pub_callback`。 |
| FAR-LIO | `tam_state_estimation_node` 源码未显式建 callback group；测量 callback 更新输入槽，固定周期 `function_queue_callback` 执行 Watchdog、状态机和模型 step。 | `TopicWatchdog`/StateMachine 按传感器状态选择 OK/WARN/ERROR/STALE 与 backup IMU；`IMUHandler` 对有效输入做平均并维护 bias FIFO，模型更新由周期任务集中执行。 | 参考价值是有效性、主备与 stale 状态管理；它不是“把任意旧 IMU 时间戳推进成连续”的许可。见 FAR-LIO `tam_state_estimation_node/node.hpp`、`state_machine.hpp`、`imu_handler.hpp`。 |
| 当前 15D ESKF | 2 线程 MTE；Bosch/VN 共用独立 MutuallyExclusive 接收组；1 ms timer、initial pose 输入与 relocalize service 共用独立 MutuallyExclusive 计算组；传感器回调轻量入统一有界队列。 | DelayedReplay 由计算组唯一写入者按原始 Header 排序/提交；`mutex_` 保护状态，FIFO mutex 只保护短入队/出队。全包既有最大队列等待 2.729 ms、最大 Replay 1.434 ms、零 pending 重试；epoch 过滤隔离重置前已入队输入。 | ESKF 必须真实传播 IMU，因此需显式区分短 hold 与超限缺口。超过 50 ms 不继续假装连续；Committed IMU 年龄超过 100 ms 标 DEGRADED、超过 3 s 标 LOST。 |

## I5-Final 测试

- 正式 Release 编译：`CMAKE_BUILD_TYPE=Release`，实际 `CXX_FLAGS = -O3 -DNDEBUG -std=gnu++17 ...`。源码生产路径无 `assert()` 依赖。
- `colcon test --packages-select eskf_localizer --event-handlers console_direct+`：Core 12/12、Adapter 10/10 通过。Adapter 新测试覆盖真实恢复样本 Header 的新鲜、未来、过期与非有限数据边界；既有测试覆盖 40 ms 短缺口、超过 50 ms 等备源及 Bosch 回归。
- 较早 Domain 81 故障注入只验证了 Kistler-only 静止分支；最终 Domain 87 故障注入覆盖 raw EAV25 缺失拒绝、Wheel-only 静止与运动否决、重复/陈旧初值、global_init 输出 retry、LOST 后新鲜 IMU + Wheel 静止恢复。脚本：[smoke_relocalize.py](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/test/smoke_relocalize.py)。
- 较早 Domain 80 短测使用 `use_wheel_fallback=false`，故其 Enter retry 被拒绝是当时配置预期，不代表本轮整改结果。
- 本次 Domain 82 真实 Loop44 0–35 s 回放启用 Loop44 EAV25 兼容输入。SQLite 核对窗口内 raw Wheel 4,955 帧、Kistler measurement 4,992 帧、KistlerStatus 200 帧；首个 Kistler status `stst=1`、速度字段为零；raw Wheel 从 Header `1763205420.0444444` 起连续到 `1763205439.8606200`，观测速度为零。实时 ESKF 有 `replay_source=WHEEL`，无队列/输入丢帧；最大 IMU receive gap 12.241 ms、queue wait 1.060 ms、oldest input age 0.855 ms、Replay 0.079 ms、queue peak 11、pending retry 0。按原 Enter 操作发起第二次 GPU BBS + CUDA-NDT，耗时约 1.82 s，ESKF 确认 `GLOBAL_INIT_RETRY_ACCEPTED`；新 epoch pose Header `1763205443.063689951`，真实 IMU Header `1763205443.061587000`。这验证真实 global_init 重试，不是全包定位精度结果。
- 正式工作区 Release 编译及 Core/Adapter 测试通过（12/12、10/10）。未运行 Loop44 全包，也未启动 I6 精度实验。复现命令见新增的 `test/velocity_source_restore.md`。

  ```bash
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  colcon --log-base /tmp/i5_init_log build --packages-select eskf_localizer \
    --build-base /tmp/i5_init_build --install-base /tmp/i5_init_install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
  colcon --log-base /tmp/i5_init_test_log test --packages-select eskf_localizer \
    --build-base /tmp/i5_init_build --install-base /tmp/i5_init_install \
    --test-result-base /tmp/i5_init_test_result --event-handlers console_direct+
  ROS_HOME=/tmp/i5_ros_home \
    LD_LIBRARY_PATH=/tmp/i5_init_build/eskf_localizer:$LD_LIBRARY_PATH \
    ESKF_NODE_BINARY=/tmp/i5_init_build/eskf_localizer/eskf_node \
    ESKF_CONFIG="$PWD/src/a2rl_localization/eskf_localizer/config/loop44_0105_eskf.yaml" \
    ESKF_FAULT_TEST_DOMAIN=81 \
    python3 src/a2rl_localization/eskf_localizer/test/smoke_relocalize.py
  ```

- 真实 BBS 短回放使用隔离 Domain 80，启动 `ros2 run global_init global_init --ros-args -p use_sim_time:=true` 和刚编译的 ESKF（`use_sim_time:=true`），再回放：

  ```bash
  ros2 bag play /home/ltc/flyagle/data/rosbag/loop44 --start-offset 0 --clock 0.5 \
    --topics /sensor/bosch/imu /sensor/kistler/imu /sensor/kistler/measurement \
    /sensor/kistler/status /sensor/lidar_front/points /sensor/lidar_left/points \
    /sensor/lidar_right/points /flyeagle/a2rl/eav25_bsu/wheels_speed_01 \
    /flyeagle/a2rl/eav25_bsu/psa_status_02 /imu/vectornav/data \
    /vectornav/raw/attitude /vectornav/raw/common /vectornav/raw/gps \
    /vectornav/raw/gps2 /vectornav/raw/imu /vectornav/raw/ins
  ```

  此处 `--clock 0.5` 设置 `/clock` 发布频率，bag 播放速率仍为默认 1×。global_init 缺少本次短测未启动的 GNSS pose 转换节点，自动退回 FULL_MAP；BBS 与 NDT 仍使用真实 bag LiDAR。真实日志保存在 `/tmp/i5_global_init_actual80.log`、`/tmp/i5_eskf_actual80.log`。

该测试不是高速全图定位或车辆实车验收。长缺口时的行为仍是安全降级/LOST；测试验证的是静止 global_init 重试及故障边界。

## 静止航向与精度对照结论

- 用 Loop44 SQLite 的原始 Kistler、Kistler status、EAV25 `wheels_speed_01` Header 时间交叉检查：在 `stst=0`、Kistler 平面速度低于 0.1 m/s 且轮速低于 1 rad/s 的条件下，最长连续片段不足 0.2 s；不构成静止漂移试验。
- `loop35_loc` 只有 EAV25 `Kistler_Acc_Body` 版本而非当前 Kistler measurement。按后轮角速度低于 0.5 rad/s 检查，最长连续片段约 24.4 s，仍短于目标 1–3 分钟，也不能可靠证明静止航向漂移。
- 因此没有对生产 EKF 与 ESKF 做静止一分钟 Yaw、gyro-bias、NDT 创新及 TF 漂移数字对照。不能把人工零输入仿真当作真实车辆精度证据。

已核查模型差异：生产 EKF 的状态是 `[x,y,yaw,yaw_bias,vx,wz]`，用恒速平面运动传播；Loop44 配置 `predict_frequency=100 Hz`，过程噪声连续标准差 `yaw=0.005, vx=10, wz=5`，15 个延迟步。NDT pose 更新其 `[x,y,yaw]`，converter 的 100 Hz twist 更新 `[vx,wz]`。ESKF 状态为 `[p,v,R,bg,ba]`，直接使用 Bosch/VN 原始角速率和比力、ENU 重力、Kistler 平面速度与 NDT pose；冻结噪声密度 `gyro=0.005, accel=0.1, gyro-bias RW=0.0001, accel-bias RW=0.001`，正常数学与观测门控未调整。两边噪声参数量纲不同，不能把数字大小直接比较。

尚未执行固定 NDT 序列及独立闭环的精度 A/B。原因是 I5 记录只保存约 2 Hz 的 NDT/ESKF trajectory CSV，无法重放每帧相同 Header、到达顺序和 covariance 的 18k 级 NDT 观测；原始 bag 自带的历史定位输出按既定基线规则不能作为新闭环输入。没有独立真值，I5 轨迹只能说明运行表现，不能单独计算绝对精度收益。

公平 A/B 前还要确认生产 converter 的 Loop44 轮速适配：Loop44 是 EAV25；`ekf_converter` 直接订阅 EAV26 `WheelSpeed`，并不订阅供 Deskew 使用的 `/localization/wheel_velocity`。必须证明生产 converter 的 Kistler 低速分支获得有效速度，或以真实 EAV25 原始数据增加明确的兼容转换输入；不可把 EAV25 消息冒充 EAV26、不能用默认零速替代。固定观测实验应记录每帧 NDT 原始 pose/covariance、Header、接收顺序以及同一 NDT Seed 生成轨迹；闭环 A/B 再分别使用各自 Seed，并用同一 GNSS 工程参考、赛道边界及多圈一致性评估，不宣称 GNSS 为绝对真值。

## 保留项与限制

- 保留 I5 架构、15D 正常传播/观测更新、VectorNav 航向修复、真实 EAV25 Deskew 速度输入和 NDT 120 ms Seed 年龄保护。
- 没有更改正常工况 Q/R、观测门控、地图、CUDA-NDT 参数或 Deskew 配置。本轮未进行 Loop44 全包回归；服务/ epoch 代码不改变正常滤波路径，既有全包证据仍是上述 I5 报告。
- 所有既有工作区修改均保留；没有 commit 或 push。研究盘仍为只读，没有复制 bag、地图或点云。
