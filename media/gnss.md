# ESKF 卫星辅助使用说明

## 启动条件

构建时使用 Release。启动前核对 `ros2 pkg prefix eskf_localizer` 指向刚构建的工作区。
保留车辆对应的 IMU、速度、外参和地图配置。定位仅在控制隔离的图中按集成说明完成原生初始化和激活。实车模板默认 GNSS OFF。
本文模式只控制 ESKF 的 GNSS 观测，Global Init 的初值来源由其自身配置控制。

## 时间和区域

- 输入为 `/vectornav/raw/gps` 的 GPS1。天线外参相对 base_link，程序内部扣除 Bosch IMU 原点。
- 启动参数 `gnss.header_delay_ms` 表示 Header 比观测历元晚的毫秒数。目标时间为 Header 减去该值。代码默认 0，适用于已对齐的输入。实车模板保留 FA82 标定的 68 ms；GNSS 默认 OFF。对接收时刻打戳的输入，先用同设备 Common 的 TimeGPS 与 GPS1 Week/TOW 对齐测量，再在车辆参数文件中填写。避免在驱动和滤波器同时补偿。参数只读，修改后重新启动。
- 同时在独立时钟样本上计算剩余时延标准差，填入 `gnss.time_std_ms`，代码默认 0；实车模板保留 FA82 的 7.1 ms。该项只沿天线瞬时速度方向增加时间不确定度，包含转动杆臂效应。不得从定位接受率反推该值。
- 实车模板 AUTO 保持 `gnss.auto_region.enabled: true`。默认仅放行轨迹 4 且里程在闭区间 [680, 2640] m 的观测。规划输入 `/flyeagle/a2rl/planner/reference_s_distance` 的第 2、4 个元素分别为轨迹和里程。缺失、无效、ROS 接收时间超过 0.5 s 或时钟倒退时停止放行。
- 模式 1 绕过区域限制。关闭区域判断也会放开路线限制。两者均不用于限定区域的 AUTO 验证。

## 运行时切换

保持 LiDAR 开启，以下命令分别选择 OFF 和 AUTO。节点有命名空间时需使用对应服务全名。

```bash
ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes '{use_lidar_pose: true, use_gnss: 0}'
ros2 service call /set_sensor_modes eskf_localizer/srv/SetSensorModes '{use_lidar_pose: true, use_gnss: 2}'
```

确认服务返回成功。核对 `/diagnostics` 中 state 的 use_gnss、receive/GNSS 的 received 和 GNSS 的 accepted、rejected、last_good_age_s。
日志中的 `GNSS target_ns` 对应观测历元，`fused=1` 表示本次更新已提交。延迟事件可能触发重放。
观测仅用水平 ENU，fix 必须为 8 且位置、精度字段有效。二维 NIS 门限为 13.815511。
若持续拒绝，先核对时间、地图原点、天线参考点和 PosU 单位。不要放宽门限来恢复计数。

退出区域时后续 GNSS 停止进入，既往融合的状态继续传播。隔离评价输出时同时核对 TRACKING、发布激活、时钟和 Header 新鲜度。LOST 或时钟暂停时不能将持续发布视为有效定位。
