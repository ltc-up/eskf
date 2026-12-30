# 接线、配置与集成边界

## 实车接口

下表是 config/eskf_localizer.yaml 的原生产接线。仿真模板同输出契约，仅对模拟器输入、静态 TF 回退及仿真专用资格进行覆盖。两套配置均需运行于控制隔离的 ROS 图；不得与旧 EKF/Converter、第二套 NDT 或 AHRS 同时发布同名端点。绝对名称不随 namespace 改变，可使用 ROS remap。

| 输入 | 话题 | 处理 |
|---|---|---|
| Bosch IMU | /sensor/bosch/imu | 以静态 TF 旋转加速度与角速，保留物理 Header，主输入 |
| VectorNav IMU | /vectornav/raw/imu | uncompgyro/uncompaccel，TF 旋转、配对校准后备 |
| Kistler | /sensor/kistler/measurement、/sensor/kistler/status | 原始 vx/vy，状态/时间/零输出检查，杆臂及分轴资格 |
| EAV26 Wheel / Steering | /vehicle/eav26_bsu/wheels_speed、/vehicle/eav26_bsu/psa_status | 后轮平均×0.30672×cos(1.10430802e-4×转向原值)，仅纵向 |
| 四路 Radar | /sensor/radar_{front,back,left,right}/points | 实车 radar_back 名称；四路静态 TF、固定同步与独立 Doppler 速度；仅合格低速横速 |
| GNSS1 | /vectornav/raw/gps | ENU 水平天线定位，fix=8，PosU 标准差平方；默认 OFF |
| NDT | /localization/ndt_pose | map/base_link 位姿、扫描 Header、协方差有效性检查；不再重复换点 |
| 初始化、规划 | /initialpose3d、/flyeagle/a2rl/planner/reference_s_distance | 初始化与激活分开；AUTO 区域使用规划信息 |

| 输出 | 用途 |
|---|---|
| /localization/eskf/seed_odom | 独立 NDT Seed，不是控制位姿 |
| /localization/eskf/prediction | 预测可视化 |
| /localization/pose_twist_fusion_filter/kinematic_state | Raw 后验及协方差，沿用生产接口名；**不表示已经控制验收** |
| /pose、/localization/pose_with_covariance、/twist、/twist_with_covariance | Raw 的兼容发布 |
| /localization/twist_estimator/twist_from_ins、/localization/acc_lowpass | 原始选中运动信息兼容接口；加速度是选中 IMU 比力，不是质心去重力加速度；缺少任一速度轴时 Twist 可能停发，不伪造横速 |
| shadow/D、shadow/D_health | 连续后轴估计与同 Header 健康；D 独立协方差未知（NaN） |
| shadow/D_checked、shadow/D_checked_health | 可选隔离配对门，验证 Raw/D/health 一致且 50 ms 内；不接管原 Observer |
| /eskf_state、/diagnostics | 周期状态、各源健康、拒绝原因、时效及队列；正常模式没有逐扫描矩阵 |
| /localization/eskf/lidar_observation | 可选 lidar.diagnostics=true 的轻量标量逐观测记录，默认关闭；不写 CSV、不输出 P/H/K/R 矩阵 |

## 部署使用

在唯一研究工作树执行外置 eskf-workspace build/verify。启动前核查地图原点、TF、消息类型、包前缀及时钟一致；全链路放在与实际控制隔离的 ROS 域。实车 use_sim_time=false，回放使用 true。示例（仅隔离图）：

```bash
ros2 launch eskf_localizer eskf_localizer.launch.py start_ahrs:=false
```

上层需已启动 AHRS。独立 NDT 前端将初值订阅 remap 到 /localization/eskf/seed_odom。Global Init 发布初值后再激活 trigger_node；检查状态及输入新鲜度。set_sensor_modes 支持 GNSS 与地图观测模式，get_historical_pose 提供保留历史查询，relocalize 需显式授权。检查点、复信锁止和 50 ms 配对保护不得为提高覆盖而放宽。

可选 start_research_d_pair_gate:=true，research_raw_topic 与实际 Raw 名一致。此门仍为隔离验证；D covariance unknown，原 Observer 不能直接视 D 为合法定位。旧 Observer 双话题消费路径可能依赖连续 Twist，低速缺横速时不等价于旧 Converter。隔离验证 Raw 可参考已存在的 single_odometry 路径；D 的正式消费/恢复契约尚须评审。不要实际切换生产 Observer 的 use_ekf。启用不同命名空间的影子实例时需显式 remap 所有共享输出和服务，不要仅依赖 namespace。

## 参数原则

保留部署需要的源开关、话题、GNSS 时间与 AUTO 区域、IMU 超时、硬件能力、TF 回退；算法内部门槛不再通过场景 YAML 扫描。legacy_fixed NDT 原 0.25 m²、姿态 1°，移除 ROS 层无效的 position_variance/attitude_stddev 入口及已经退役的自适应模式。旧实验需使用原 commit/config。未完成的控制阻塞详见历史 FA82 报告。
