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
| /localization/twist_estimator/twist_from_ins、/localization/acc_lowpass | 原始选中运动信息兼容接口；加速度是选中 IMU 比力，不是质心去重力加速度；两轴均须已融合且各自 Header 在 IMU 时刻前 100 ms 内（含端点），缺轴跳过本帧 Twist，加速度独立发布 |
| shadow/D、shadow/D_health | 连续后轴估计与同 Header 健康；D 独立协方差未知（NaN） |
| shadow/D_checked、shadow/D_checked_health | 可选隔离配对门，验证 Raw/D/health 一致且 50 ms 内；不接管原 Observer |
| /eskf_state、/diagnostics | 周期状态、各源健康、拒绝原因、时效及队列；正常模式没有逐扫描矩阵 |

## 部署使用

在唯一研究工作树执行外置 eskf-workspace build/verify。启动前核查地图原点、TF、消息类型、包前缀及时钟一致；全链路放在与实际控制隔离的 ROS 域。实车 use_sim_time=false，回放使用 true。示例（仅隔离图）：

```bash
ros2 launch eskf_localizer eskf_localizer.launch.py start_ahrs:=false
```

上层需已启动 AHRS。独立 NDT 前端将初值订阅 remap 到 /localization/eskf/seed_odom。Global Init 发布初值后再激活 trigger_node；检查状态及输入新鲜度。set_sensor_modes 支持 GNSS 与地图观测模式，get_historical_pose 提供保留历史查询，relocalize 需显式授权。检查点、复信锁止和 50 ms 配对保护不得为提高覆盖而放宽。

默认生产构建不包含 D 配对验证器，安装能力标记为 OFF，复用安装前缀即使残留旧二进制也不会启动；仅隔离研究构建显式使用 CMake 选项 `-DESKF_BUILD_RESEARCH_D_PAIR_GATE=ON` 后，才可指定 `start_research_d_pair_gate:=true`，research_raw_topic 与实际 Raw 名一致。此门仍为隔离验证；D covariance unknown，原 Observer 不能直接视 D 为合法定位。旧 Observer 双话题消费路径可能依赖连续 Twist，低速缺横速时不等价于旧 Converter。隔离验证 Raw 可参考已存在的 single_odometry 路径；D 的正式消费/恢复契约尚须评审。不要实际切换生产 Observer 的 use_ekf。启用不同命名空间的影子实例时需显式 remap 所有共享输出和服务，不要仅依赖 namespace。

## 参数原则

保留部署需要的源开关、话题、GNSS 时间与 AUTO 区域、IMU 超时、硬件能力、TF 回退；算法内部门槛不再通过场景 YAML 扫描。legacy_fixed NDT 原 0.25 m²、姿态 1°，移除 ROS 层无效的 position_variance/attitude_stddev 入口及已经退役的自适应模式。旧实验需使用原 commit/config。未完成的控制阻塞详见历史 FA82 报告。

## 单活地图前端

通过 topics.lidar_pose 或 remap 接入一个可靠、volatile、深度 10 的
geometry_msgs/msg/PoseWithCovarianceStamped 发布者。默认仍用 /localization/ndt_pose。
Header 为扫描物理时刻，frame_id 必须为 map，完整六自由度位姿表示 map 中的
base_link，平移为米，姿态为单位四元数。前端负责地图原点、时间同步和传感器换点。
Seed 可选。禁止回灌本节点后验。启动时检查直接同名回路，转发回路和多个发布者需在部署时排除。

协方差按 ROS 行优先 x,y,z,roll,pitch,yaw 表达，地图固定轴，单位 m、rad。
必须有限，位置对角在 (0,100) m²，角度对角在 (0,50) rad²。仅作有效性标记与溯源，
不使用输入矩阵定权，不宣称其正定或已标定。后端固定位置方差 0.25 m²、姿态标准差 1°，
先全维门控再按运动证据投影。旧 lidar.mode 和 lidar.pose_observation 只在旧YAML显式提供固定值时兼容；默认不再暴露为参数。低速 Kistler 研究开关已移除；原 false 值仅兼容旧YAML，true拒绝启动。
旧 extrinsics.lidar_* 仅兼容旧参数文件，不查询激光 TF。

前端失败应停发。局部 odom、帧间增量、map 到传感器、补零低维结果、未处理共享 IMU
相关性的后验均不可接入。消息本身不含 child frame、搜索代次或相关性，部署方必须验证。

## 故障与恢复

- 切换地图或 GNSS 模式时，仅撤销对应源的当前资格、待重试观测和切换前已入队的回调。
  已提交的历史后验保留。恢复需新观测，GNSS AUTO 出区后不能作为复信依据。
  上游或 DDS 中尚未进入本节点的旧消息无法凭本地接收时间识别，换前端前须排空。
- Bosch 超过 50 ms 无法直接续推时，允许已校准的 VectorNav 用连续 Header 补桥。
  若备份禁用、备份首帧已越界，或 Bosch 超前最后提交时刻超过 500 ms（备份缓存长度）
  仍无法补桥，则停止输出并要求重启。此后迟到的备份不能恢复旧进程。
  双路静默或仿真暂停本身不消耗此等待窗口，输出仍须独立检查时效。
  时钟回拨或运行中切换时钟域也要求重启。要求重启期间不再入队，状态与传感器诊断均报 ERROR。
  停车确认后结束旧进程，清除上游旧队列及保留初值，重新启动并用本代真值证据初始化与激活。
  不支持行驶中跨缺口复位。失联期间即使未确定永久断档也必须检查输出年龄。
- 初值话题只用于首次初始化。运行中只接受显式 relocalize 服务，需确认静止、
  新鲜运动证据、新扫描及与扫描调试结果一致的 ENU 位姿。先等扫描结果再调用。
  上游没有搜索 ID，重复同位姿无法证明唯一对应关系。
- /diagnostics 的 eskf_localizer/output_trust 报告共用资格。Raw 仍可作为隔离诊断流，
  不得以收到 Raw 判定可用。暂停或超过 50 ms 未更新时不可用。下游必须独立检查
  Header 和接收超时，100 ms 周期诊断不能代替实时看门狗。暂时 LOST 或高速光学
  缺失会撤销可信度；连续传播且重新 TRACKING 后，须在故障之后实际接受新鲜、
  两轴有信息的地图位置（或有效 GNSS 位置），协方差有界且状态有效，方可自动复信。
  持续 IMU 冲突和非有限状态仍要求受控重定位/重启；停发再启动不清除故障。
  D 仍需逐帧检查 D_health；原始诊断流不是控制授权。
- 制动跨过 1 m/s 时，前一帧高速 Kistler 暂时压制的最新轮速可由同 Header 的低速
  Kistler 重新进入原有等待窗口，不用更晚的低速判定释放此前被压制的轮速。
  同 Header 先评估选中的光学行，再评估 Wheel，最终按重放修订归属。已发布历史不补发。
  地图策略诊断报告最近全权重水平观测、当前行数和两轴信息。低速受限时用速度和
  XY 方差和判断降级，门限仍待整车验证。

轮速生产入口只接受 EAV26 原始 WheelSpeed（保留物理 Header）。Kistler 使用其实际 EAV25 消息类型；协议字段仅在 VelocityAdapter 和 ROS 注册边界出现，内部仲裁与滤波只消费通用测量类型。EAV25 旧轮速/派生 Twist 入口已退役，旧配置 false 仅作迁移；true 拒绝启动。

### 连续输出开关

`output.continuous_enabled: true/false` 控制 D 的独立连续位姿与健康话题（保留 `shadow/D`、`shadow/D_health` 的已有名称与语义），打开不改变 Raw、Seed 或后验；关闭时不构造 D 输出器，也不创建对应发布器。历史配置 `shadow.d_enabled` 仍可显式输入并迁移到唯一开关，两个键冲突时拒绝启动。两份当前部署 YAML 均保留开启，裸节点默认关闭。D 不具备独立认证协方差，不能以此开关自动替换生产正式位姿或 Observer 控制输入。
