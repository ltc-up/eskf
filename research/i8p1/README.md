# I8-P1 Loop10 ROS 回放与录制

本入口从 Loop10 bag 偏移 350 秒播放真实原始传感器话题，使用 bag 内原生产
EKF 在偏移 350.006 秒的 `map`/`base_link` 位姿作为 ESKF 初值。脚本在
`/clock` 运行后通过 `ros2 topic pub --once` 发布
`geometry_msgs/msg/PoseWithCovarianceStamped` 至 `/initialpose3d`，随后调用
`/trigger_node`。本流程不启动 `global_init`；NDT、Deskew、AHRS、Observer
和 ESKF 仍由同一 launch 启动。初值 pose 保持录制精度，Header 使用发布时
的 `/clock`，以符合 ESKF 五秒初值新鲜度门控。原 EKF 录制 Header 是历史
数据，不能直接作为当前回放初始化时间。

```bash
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source /tmp/i8p1_install/setup.bash
python3 research/i8p1/run_loop10_ros.py \
  --out '/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p1_production_2026-12-02/manual_ekf_seed_350_1160' \
  --start 350 --duration 810 \
  --eskf-config config/eskf_localizer.yaml
python3 research/i8p1/analyze_ros_outputs.py \
  '/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p1_production_2026-12-02/manual_ekf_seed_350_1160/ros_outputs' \
  '/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p1_production_2026-12-02/manual_ekf_seed_350_1160/analysis'
```

输出目录包含 `manual_initial_pose.log`、各进程日志、实际 ROS 输出的
MCAP、`COMPLETE` 或 `FAILED`。MCAP 可由 PlotJuggler 的 rosbag2 插件
直接打开；含正式 Odometry、NDT 位姿及诊断、Kistler、Wheel、IMU、GNSS
等必要话题，不含原始点云。输入 bag 与地图不复制。

此初值只适用于 Loop10 偏移 350 秒附近，不能作为实车或其他 bag 的固定
初值。正式实车启动仍使用人工确认的 global_init 流程。
