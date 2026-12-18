# I8-P1 工程回放结果（2026-12-02）

## 初值与运行方式

按操作要求，Loop10 回放没有启动 `global_init`。使用已有 bag 中原生产
EKF 在偏移 350.006216299 秒的 `map`/`base_link` 位姿：

- 位置 `(0.3538441491027241, -131.83216765238288, -1.9536643900068908)` m；
- 四元数 `(-0.018566056537412376, 0.003094461037288638,
  0.0727253759803665, 0.99717438070984)`；
- 原录制 Header `1792252774.314248209`。

播放时通过 `ros2 topic pub --once --qos-durability transient_local`
向 `/initialpose3d` 发送上述 EKF pose，Header 取实时回放 `/clock`
`1792252775.650242531` 附近，以满足 ESKF 的五秒新鲜度校验。
初值接受、初始化、人工 trigger 激活各一次。初次 60 秒短测和随后的
350–1160 秒连续回放都没有 `global_init` 进程。长回放实际消息与时间
见归档目录 `manual_initial_pose.log`。长回放发出的协方差是消息默认零值，
ESKF 初始化只读取 pose 和 Header，不使用该协方差。后续脚本已将原 EKF
录制协方差一并写入消息，ROS 消息解析已静态核验。

使用 `map_1224.pcd`，SHA256
`976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`。
NDT、Deskew 使用冻结 Loop10 配置。正式 ESKF 使用原始 Kistler
速度、原 Header DelayedReplay、15D 状态、`use_gnss=0` 和
`output.formal_100hz=true`；未启用研究平滑候选。

## 810 秒实际 ROS 闭环

| 项目 | 结果 |
|---|---:|
| 连续回放 | 偏移 350–1160 秒，完成 |
| ESKF 状态 | `TRACKING` 772 次摘要，`DEGRADED/LOST` 均为 0 |
| NDT 消息 / LiDAR 融合 | 16,114 / 16,114 |
| LiDAR 拒绝 / deferred | 0 / 0 |
| `TARGET_TOO_SMALL` / 队列丢弃 | 0 / 0 |
| 正式 Odometry | 80,458 条，Header 重复 / 倒序均为 0 |
| 正式输出频率 | 99.81 Hz |
| Header 间隔 P50/P95/P99/Max | 10.02 / 10.92 / 15.03 / 30.35 ms |
| 输出状态年龄 P50/P95/P99/Max | 1.19 / 2.55 / 4.44 / 16.25 ms |
| NDT 观测年龄 P50/P95/P99/Max | 54.98 / 64.57 / 70.60 / 116.21 ms |

实际 ROS Odometry、NDT 位姿、诊断及输入话题录制为 MCAP，可直接用
PlotJuggler 的 rosbag2 插件打开。没有复制输入 bag、点云或地图。

## 相同时间窗原 EKF 参考

以原 Loop10 bag 的已录制 EKF 输出为参考，选取共同 Header 窗口
`1792252777–1792253584`，同样用 100 Hz 输出、三维 Odometry pose 和
自身输出速度计算。两套系统的闭环反馈、初值和历史输入不完全相同；这些
指标不能视为独立定位精度真值。

| 移动段 P95 | 原 EKF | 本次 ESKF |
|---|---:|---:|
| 横向位置步长 | 0.79 mm | 3.79 mm |
| 横向位置减速度积分残差 | 0.81 mm | 3.86 mm |
| 姿态减角速度积分残差 | 0.913 mrad | 0.425 mrad |
| 速度差分 jerk | 608 m/s³ | 233 m/s³ |

横向连续性仍弱于原 EKF，不应以当前 jerk 或姿态指标单独宣称整体
平滑性优于原 EKF。没有经过时间、杆臂和质量独立核查的 GNSS/INS
真值，绝对精度本轮不可判定。

## Observer 与工程修复

研究 launch 将 `use_eskf_posterior_velocity=true`，Observer 在 EKF
接口路径使用 Odometry 后验 `vx/vy/vz`、角速度和协方差，再执行原有
后轴至重心转换。抽查录制数据：Odometry `vy=-0.05339 m/s`，
`wz=0.15701 rad/s`；Observer 重心 `vy=-0.32471 m/s`，符合现有
`-1.734 m` 纵向杆臂转换。发现 Observer 使用浮点 `sec*1e9`
导致 timestamp 与 Odometry Header 有最多约 128 ns 的舍入差；已
将 EKF/ESKF 接口路径改为整数纳秒乘法并通过 Release 编译。该修复
发生在 810 秒回放之后，尚未再做 ROS 回放验证。

另外，Kistler/Wheel 仲裁现在要求 Kistler 有近期有效物理样本及
有效状态，避免故障状态下抑制 Wheel；正式 100 Hz 输出以真实所选
IMU Header 调度。ESKF、Observer Release 构建通过；Core、Adapter、
Periodic、Converter 四个 ctest 目标全部通过。

## 结论与边界

**Loop10 手动 EKF 初值闭环与正式输出时序：PASS。生产部署：NO-GO。**
理由是原 EKF 横向位置速度残差仍显著更小，绝对精度参考缺失，且
实车硬件、真实断流恢复、长时可靠性及上述 Observer 纳秒修复尚未完成
运行验收。现阶段可将该版本用于隔离回放与 PlotJuggler 检查。

归档目录：`/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p1_production_2026-12-02/`。
`manual_ekf_seed_350_1160/ros_outputs` 为本次实录 MCAP，
`manual_ekf_seed_350_1160/analysis` 为指标、NPZ 与时序图；
`ekf_reference_350_1160` 为已有 EKF 录制的同窗指标。
