# I8-P3 点云观测协方差验证结果

日期：2026-12-04。基线：外部 ESKF 仓库 `ce2ad78d6db09f7121eab5b5907589e72218044a`。地图：`map_1224.pcd`，SHA-256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`。所有回放使用 Loop10 原始输入偏移 350 s、手动生产 EKF 位姿初始化、CUDA-NDT、Deskew、1×播放及原 15D ESKF；未启用 global_init，未录制点云。

## 已完成的运行

- A：`legacy_fixed`，位置方差 XYZ=`0.25 m²`，姿态标准差=`1°`，完整 350–1160 s。记录 80,465 个正式 Odometry 和 16,115 个 NDT 观测。
- R1：`calibrated_fixed`，位置方差 XY=`0.05 m²`、Z=`0.25 m²`，姿态标准差=`1°`，完整 350–1160 s。为隔离域外DDS断链，重跑采用 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`；记录 80,456 个正式 Odometry 和 16,121 个 NDT 观测。首次 R1 回放在约557 s处停滞，保留于 `R1_350_1160/` 并标记 `FAILED`，不纳入统计；完整重跑位于 `R1_350_1160_retry1/`。
- A、R1各自有独立MCAP，完整 Header 覆盖约806.1 s。两次运行从相同原始传感器区间与初值开始，但闭环状态和后续 NDT Seed 不同，因此不是固定观测的单变量滤波重放。

## 接线、数据契约与消息质量

完整 R1 包含 `/localization/lidar_match`（`eskf_localizer/msg/LidarMatch`）、旧 `/localization/ndt_pose`（`PoseWithCovarianceStamped`）、`/localization/eskf/lidar_observation`（`DiagnosticArray`）、正式 Odometry、prediction、ESKF状态、诊断、IMU、Kistler、Wheel、GNSS/INS及`/clock`。MCAP中原子匹配、NDT位姿、ESKF诊断均为16,121条；物理观测ID唯一16,121个，诊断ID+Header精确配对16,121/16,121，原子匹配与NDT位姿Header配对16,121/16,121，无错配。消息元数据表明匹配、观测诊断、NDT位姿和正式Odometry均为可靠传输、volatile、KeepLast depth 10；输入IMU使用BestEffort QoS。旧NDT话题仍发布，但本轮融合使用原子输入。

CUDA PCL Fitness与CUDA归一化 `match_score` 分开统计：R1有15,994帧完整 CUDA PCL Fitness，另127帧使用 `cuda_ndt` 后端且无该Fitness；两种后端的native score分布不混合。PCL Fitness中位数/ P95 / P99 /最大值为0.148/2.214/7.881/11.146；CUDA-PCL native score为0.263/0.312/0.329/0.351。R1中16,120帧收敛，1帧未收敛；对应点数P50/P95/P99为1,692/3,188/3,865。Fit缺失是后端/完整性差异，不等价于匹配失败。

## A 与 R1 的观测更新

A将16,115帧全部接纳，包括1帧`converged=false`；这是legacy兼容行为，也说明A本身不提供质量拒绝。R1接纳16,117帧，3帧因`LIDAR:NIS_GATE`拒绝，1帧因`INVALID_MATCH_OR_METADATA`（未收敛）拒绝；无延迟更新，`recovery_requested=0`。诊断融合状态有4帧进入`PENDING_RECOVERY`，不等同于已重定位。

R1在观测处实际R为XY 0.05、Z 0.25 m²，姿态1°。R1标准NIS P50/P95/P99/最大值为0.137/1.316/4.086/33.547；独立的固定参考门控统计量（按legacy参考R）为0.065/0.761/3.296/20.053，不应把参考统计量解释成R1测量模型下的标准NIS。A中二者相同（R=.25 XYZ），NIS P50/P95/P99/最大值为0.093/0.812/3.406/13.912。

R1位置Kalman增益对角线中位数X/Y/Z为0.0416/0.0336/0.0651；A为0.0195/0.0154/0.0651。R1在已融合观测处的Header时刻Joseph位置修正绝对值P50为东/北/上1.20/1.34/2.00 mm，P95为4.51/5.22/11.38 mm；A P50为0.95/1.05/1.99 mm，P95为3.68/3.32/11.45 mm。它证明R1提高了部分水平更新增益和修正量，不证明这些修正更接近真实位置。

R1在Loop10偏移499.234 s有一帧约0.61 m北向创新被NIS门控；900.284/900.334 s连续两帧约1.28–1.30 m北向创新被门控。这些帧的PCL Fitness约0.15–0.17且收敛。它们可能是预测漂移后的正确纠错，也可能是错配；当前数据没有独立位置依据判定。不得将这3帧直接称为错误匹配或正确观测。相同创新区间应作为PlotJuggler重点窗口。

## 定位差异与实时性

R1与A在共同Header的80,445个输出中，水平轨迹差异P50/P95/P99/最大值为4.3/10.0/13.6/27.0 cm。用速度>10 m/s且`|yaw_rate|/speed >= 0.02 rad/m`作为高速度转弯代理时，1,297个样本的候选间差异P50/P95/最大值为10.8/14.6/15.2 cm。Planner `/flyeagle/a2rl/planner/reference_s_distance`在本次运行中没有发布者，未录入MCAP；因此不能按正式赛道里程或规划线准确分圈/弯道。上述转弯代理和生产EKF对照只能说明候选间轨迹分歧。

相对Loop10原生产EKF（不是独立真值），A与生产EKF的水平差异P50/P95/P99/最大值约8.13/19.2/35.2/43.7 cm，R1约8.25/22.8/39.1/47.7 cm。高速度转弯代理区间分别约13.2 cm与22.0 cm（P50）。这不能证明R1精度更差或更好；独立参考原点、杆臂和时间语义未足以支持绝对误差结论。

R1正式输出99.81 Hz，Header间隔P50/P95/P99/最大值10.019/10.920/15.029/30.355 ms，状态年龄P50/P95/P99/最大值1.08/2.45/4.23/15.77 ms。NDT总匹配耗时P50/P95/P99/最大值1.396/2.333/3.398/6.409 ms，处理间隔约50.0 ms，Profiler队列丢弃计数为0。A对应99.81 Hz、NDT总匹配P50/P95/P99/最大值1.501/3.596/5.107/6.811 ms，队列丢弃为0。未测量ESKF单次更新、DelayedReplay重传播或诊断序列化的独立CPU耗时；因此这里只能说输出频率、状态年龄和NDT队列未显示明显实时退化，不能给出完整实时性证明。

## R2、恢复与阶段决定

候选R2阈值（CUDA PCL Fitness GOOD≤4.2、SUSPECT≥20.5，DEGRADED倍率3）仅作实验配置。对A的完整Loop10数据离线套用时，Fitness可用帧中411/15,988（2.57%）落入中档，0帧进入SUSPECT档；另127帧缺Fitness。R1固定协方差模式没有选择Fitness后端质量策略，因此16,120帧被标作`DEGRADED/QUALITY_UNAVAILABLE`，这不影响R1固定R。历史Loop8的Fitness分布来自不同闭环Seed，报告已明确无绝对真值及因果证明。尤其本轮3个NIS门控帧Fitness很低，Fitness阈值无法判断它们是否为正确的大创新。

故本轮不运行R2长回放：现有质量元数据足以验证接口、区分未收敛和展示Fitness分布，但不足以证明能可靠区分真实错配与正确大创新；阈值没有获生产认可。R3方向权重与子空间策略保持关闭。没有执行自动重定位；Recovery请求计数为0。Loop8历史闭环材料仅作风险上下文，没有用本轮A/R1配置重放历史失败窗口。

结论：目前不能判定原固定R过于保守，不能判定R1改善绝对定位；R1确实提高了水平增益，但也门控了3个大创新，其中两帧连续且Fitness低，正确性未知。错误匹配风险是否上升尚无标签证据，R2分类能力未获证明。保留A作为兼容/回退基线，保留R1作为待独立参考及大创新验证的研究候选，R2只保留未准入实验配置；**本轮不作生产GO**。

## 工程与复现

Release验证：外部ESKF Release重建后CTest 5/5测试目标通过；本轮修正NDT profiler `log_dir`读取后重建Release，NDT测试4/4通过；runner和分析脚本`py_compile`通过。未执行超出本范围的真实数据回放或长时间ROS闭环；本报告中的两个810 s闭环回放为本轮授权实验。初次R1因CycloneDDS子网发现进入暂停，已保留失败记录；增加本机发现范围后完整R1完成。

运行包与分析归档在`/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i8p3_2026-12-04/`。完整运行分别为`A_350_1160/`和`R1_350_1160_retry1/`；失败片段为`R1_350_1160/`。每个MCAP包含真实Header与`metadata.yaml`中的话题类型/QoS。推荐PlotJuggler载入A、R1两份MCAP并分别使用`A/`、`R1/`前缀；查看R1 Header偏移499.234、502.934、900.284、900.334 s及对应`raw_innovation`、`reference_statistic`、`nis`、`kalman_gain`、`header_joseph_dp_map`、quality reason、fusion state和速度/角速度。

详细逐帧表：各运行`analysis/observations.csv`；摘要：`analysis/metrics.json`；正式Odometry连续性分析及曲线：`analysis_i8p1/`。原始Loop10 bag与地图未复制，点云未录制。
