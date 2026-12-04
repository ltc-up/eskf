# I8-P2 源码审计与工程交付（2026-12-04）

## 范围、版本与证据

外部仓库 `/home/ltc/flyagle/eskf_localizer` 原始 HEAD 为 `81869bf`，开始时工作树干净。
正式包 `/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer` 与其生产代码一致；
父仓库 HEAD `dfea8809`，存在用户已有改动，且正式 ESKF 包尚未由父仓库跟踪。本轮不提交父仓库。
新增代码默认 `legacy_fixed`，保留原适配器哨兵、5 m/5°物理门和 6D NIS 阈值 22.457744。
本轮只读源码、构建、人工数学/状态机测试；未读取真实 bag/PCD，未启动 ROS 回放或闭环，未搜索参数。
历史报告中的数据是证据复用，不是本轮实验，不构成精度或生产准入结论。

参考源码快照保存在新加卷 `phase_i8p2_2026-12-04/reference`。网络 API 限流后使用
`git ls-remote` 固定 SHA，再下载对应 raw 源码；PX4、X-ICP 采用稀疏源码 checkout，无数据集下载。

| 仓库 | 审计版本 | 实际源码入口及关键函数 |
|---|---|---|
| FAR-LIO | `ef20510316ad1f8dbf2e428e4a193f700493eccd` | `lib_cpp/odometry_cpp/modules/covariance_handler/include/covariance_handler/{constant_covariance,covariance_handler_base}.hpp`，`get_pose_covariance/matrix2array`；`modules/registration_handler/include/registration_handler/gicp.hpp::GICPFactor::operator()` |
| FAR-LIO EKF | 同上 | `lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/{base,ekf}.hpp`，`set_position_covariance/update_measurement_covariance_matrix/update_measurement_matrix/update`；`state_estimation.hpp::set_input_position/set_input_orientation/step`；`helper/outlier_rejection.hpp::mahalanobis_outlier_rejection<EKF_3D>`；`ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp::model_update_callback` |
| PX4 | `903f2339a7268d72a83e2f2c02ed326d13d7b4b0` | `src/modules/ekf2/EKF2.cpp::UpdateExtVisionSample` 对应 EV 输入块；`EKF/estimator_interface.cpp::setExtVisionData`；`EKF/aid_sources/external_vision/ev_control.cpp::controlExternalVisionFusion` 及 `ev_{pos,height,yaw,vel}_control.cpp::controlEv*Fusion` |
| ArduPilot | `10576ddc7df006494eb03bfbff6c649f198904af` | `libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp::writeExtNavData/writeExtNavVelData`；`AP_NavEKF3_PosVelFusion.cpp::SelectVelPosFusion/FuseVelPosNED/SelectHeightForFusion/ResetPosition`；`AP_NavEKF3_MagFusion.cpp` 外部 yaw 分支；`AP_NavEKF3_Control.cpp` aiding/source 状态 |
| LIO-SAM | `0be1fbe6275fb8366d5b800af4fc8c76a885c869` | `src/mapOptmization.cpp::LMOptimization/publishOdometry`；`src/imuPreintegration.cpp::odometryHandler`、构造函数噪声模型 |
| X-ICP 公开实现 | `leggedrobotics/perfectlyconstrained`，`0fbe4175ea205a271f85287abfd8048e5f7dd32a` | `libpointmatcher/pointmatcher/ICP.cpp::detectSubspaceLocalizability/decideLocalizabilityLevel/detectLocalizability`；`ErrorMinimizers/PointToPlane.cpp::compute_in_place`、等式/不等式求解与 projection 分支 |
| Autoware Core | `ae6d4ac7cdaf4e8ac9d74760b48b0b8c67b4c4b4` | `localization/autoware_ndt_scan_matcher/src/ndt_scan_matcher_core.cpp::estimate_covariance` 与匹配发布；`src/ndt_omp/estimate_covariance.cpp::estimate_xy_covariance_by_laplace_approximation/estimate_xy_covariance_by_multi_ndt/estimate_xy_covariance_by_multi_ndt_score/adjust_diagonal_covariance` |

X-ICP 最初猜测的 `ntnu-arl/X-ICP` 仓库不存在，未以此作为证据。经作者
[论文页面](https://www.turcantuna.com/publication/TRO/) 的 Code 链接核实为
[perfectlyconstrained](https://github.com/leggedrobotics/perfectlyconstrained)，该仓库明确含 X-ICP detection；
它是公开的后续比较实现，不能冒称原论文未公开的完整原始代码。

## 参考机制对照与适用边界

### FAR-LIO：三层协方差不能混用

1. `GICPFactor` 的 3×3 精度来自 map/frame 点局部协方差之和的逆，用于点残差加权和 JTJ；它不是位姿观测 R。
2. `ConstantCovariance::get_pose_covariance` 从零 6×6 开始，经 `matrix2array` 的对角下限输出。
   因而该模式实际发布配置的常量位姿方差，与当前点集/收敛分数无关。
   `config/far-lio.yml` 的位姿下限为平移 `[.01,.01,.02] m²`、姿态 `[.02,.02,.0001] rad²`。
3. `set_input_position/orientation` 仅在启用测量自适应时把消息对角线送进 `R_adaptive_`。
   `KFBase::update_measurement_covariance_matrix` 再用 `R_init` 保护实际 EKF R 下限。
   同配置 LiDAR 位置 `R_init=[.05,.05,.07] m²`，姿态 `[.3,.3,.0002] rad²`。
   所以发布 .01 不意味着 EKF XY 实际用 .01；配置的姿态下限也不是 1°标准差。
4. valid bit 改变会把对应位置 R 抬到 adaption limit，姿态为 limit/100；之后按每步 decay
   回到目标。默认源码 limit=1.5、decay=.00165，姿态 decay/5。这是按更新次数变化，不能直接套为赛车恢复秒数。
5. `update_measurement_matrix` 同时按 fusion mask 缩放 H；不能只读 `EKF::update` 的残差置零就认为其仍保留原 H。
6. `mahalanobis_outlier_rejection<EKF_3D>` 把位置残差转车体方向，再按方向 outlier bounds 裁剪；
   这些 bounds 构造的是残差空间度量，不是通过真实 S 计算的标准 NIS。
7. ROS `model_update_callback` 每个周期遍历已 received 通道，延迟补偿后将 pose covariance
   乘以 `1 + virtual_scale*time_diff`，默认 virtual_scale=10；这与 EKF 的 valid-bit 恢复是两个机制。
   本轮两者均不移植，也不引入其周期虚拟观测重复融合。

借鉴：基础 R/下限、独立源质量、有限恢复权重。保留本项目 Joseph、历史时刻更新和显式重定位。

### PX4 EKF2 与 ArduPilot：生命周期先于噪声调节

PX4 `EKF2.cpp` EV 输入检查坐标系/有限值，`EV_NOISE_MD==0` 且消息方差有限时选择
`max(消息方差,配置噪声标准差²)`，否则使用固定噪声²。之后各通道还有最小方差保护。
`controlExternalVisionFusion` 在延迟 IMU 时刻取样，检查 quality、相邻观测间隔和最近接收时间，
独立调用位置、高度、yaw、速度控制。`controlEvPosFusion` 的方差还涉及姿态对杆臂的贡献、
参考系对齐及偏置估计；不能只拷贝其 R 数值。各通道维护 last_fuse、创新 gate、启动/停止条件。
reset_counter 改变、恢复融合和所有高度源失效时可能进入不同 reset 分支；这些是飞控策略，未移植。

ArduPilot `writeExtNavData` 拒绝 NaN、限速、使用 delay_ms 与采样间隔修正时间，存入历史 buffer；
位置/yaw reset 标记与普通连续更新分开。`FuseVelPosNED` 对 EXTNAV `posErr/vel.err`
先 constrain 后平方（输入为标准差），并区分融合 R 和部分数据检查 R；XY、Z、yaw 的源选择独立。
高度 EXTNAV freshness 检查约 500 ms；超时与 aiding 切换、重启源、状态 reset 是不同分支。
本项目不将两者的自动 reset、NED 状态模型、输出预测器或飞控阈值移植到 ESKF。

### LIO-SAM、X-ICP、Autoware

LIO-SAM `LMOptimization` 首迭代对 `AᵀA` 做特征分解，阈值数组均为 100，清掉弱特征方向，
构造 `matP=V⁻¹ V2` 并投影配准增量。`publishOdometry` 用 covariance[0] 的 0/1 传递退化标记；
`imuPreintegration` 据此在 correctionNoise 与 correctionNoise2 间切换。
前者标准差 `[.05,.05,.05,.1,.1,.1]`（rad 在前、m 在后），后者全 1。
这是配准优化投影加后端离散噪声切换，不是已标定的完整6D绝对协方差。

X-ICP 公开实现分别处理平移/旋转的局部特征方向，累计对应法向/旋转贡献对特征向量的 alignment，
按 strong/minimal alignment 与信息量阈值分出 localizable/partial/non-localizable，
partial 情况采样并形成约束；`PointToPlane::compute_in_place` 使用等式、不等式或 solution remapping。
它不能证明匹配位于正确全局分支，不能把小特征值直接转为本项目绝对位姿方差。
本项目只实现后端 `A r, A H, A R Aᵀ`；未复制其配准内部采样/约束优化。

Autoware 默认 FIXED_VALUE，对固定协方差做姿态旋转；非固定模式仅替换 XY 2×2。
Laplace 使用负 XY Hessian 的逆；MULTI_NDT 实际从多初值再优化，MULTI_NDT_SCORE 用多个位姿评分加权。
之后按 scale_factor 和车体方向固定对角下限调整。其收敛判定综合迭代/振荡与 score，
另发布 initial-to-result 距离等诊断。以上绝非通用的6D真值协方差证明，本轮不做多次匹配。

## 当前项目源码链路

| 模块/路径（相对 localization） | 核查结论 |
|---|---|
| `lidar_ndt/include/lidar_ndt/ndt_registration.h::RegistrationResult` | CPU/CUDA 共用结果，但 native score 定义不同；提供 candidate_valid/converged/exit_reason、原生协方差、可选 Hessian、对应数、PCL fit 等；CPU 不提供 native covariance |
| `lidar_ndt/src/ndt_registration.cpp::alignCpu/alignCuda` | CPU Fitness 是 PCL nearest-neighbour MSE，越小越好；CUDA match_score 为 source_count 归一化似然，通常 [0,1]，越大越好；可选 PCL fit 与 normalized match_score 分开 |
| `ndt_gpu_matcher/src/ndt_gpu_matcher.cpp::evaluateQualityAtPose` | 最终质量另算 average GN information、robust_mahalanobis_sum/(3N)；特征下限后 `covariance_scale * residual_scale * I_regularized⁻¹`；不是优化器真实 score Hessian 的通用逆，也未经绝对尺度标定 |
| `lidar_ndt/include/lidar_ndt/measurement_policy.h::applyCpuMeasurementPolicy/applyCudaMeasurementPolicy` | CPU 要求 converged/finite Fitness，消息位置对角=Fitness、姿态=.5 Fitness；CUDA 要求 candidate_valid、finite transform、native covariance 对角正且近对称；可用 PCL fit 时优先用同类伪协方差，缺失时回退 native |
| `lidar_ndt/src/ndt_component_node.cpp::finalizeFrame` | Header=context.stamp 原始扫描时刻；map→base_link。无效时 pose 退回 seed，位置哨兵100、姿态50；不能把无效帧 seed 当一次新绝对观测。额外原子消息仅复用现有结果，无新增点云复制/匹配 |
| `eskf_localizer/src/adapters/lidar_pose_adapter.cpp::convert/convertPose` | legacy frame=map、stamp>0、位置有限、合法 quaternion，位置协方差对角必须 (0,100)、姿态 (0,50)；原始协方差只保留不融合。非 legacy 原子无效标记可携带哨兵进入 INVALID 生命周期，仍不融合 |
| `src/measurements/lidar_pose.cpp::linearize/physicalGate` | 状态 p 在 IMU 原点；预测 base p=x.p−x.R*lever，仅此处一次杆臂；位置残差 map，姿态 `Log(R_priorᵀR_match)` 为 prior-body 右扰动；H 的位置姿态块 R*skew(lever)，姿态块 I |
| `include/eskf_localizer/delayed_replay.hpp::SensorEvent` | 研究字段 covariance_diagonal/scale、gate_covariance、robust_mode 原本已存在，不重复另造；新正式非 legacy 分支完全忽略这些研究字段 |
| `src/delayed_replay.cpp::step/ingest/reset` | 500 ms 历史；按 Header/源去重和排序；重算后缀时从前一 Snapshot 恢复 manager state；失败 IMU gap 回滚后缀；reset 清 manager state 与 seen/events；新模式拒绝 event/Header 不一致 |
| `src/kalman_filter/eskf_filter.cpp::josephUpdate` | 原 r/H/R 维数、finite、R 对称/SPD、P 合法性检查；S solve、NIS、修正域 guard、Joseph 和 SO(3) reset 不变；新增诊断 K 和 Header 时刻 dp，不裁剪创新 |
| `src/state_estimator.cpp::submit/retryPending/complete/relocalize` | 延迟待队列有界，HealthMonitor/StateMachine 只在物理提交完成时计数；fusion cache 对投影 R 不冒称 X/Y/Yaw 方差（置缺失），但保留融合 Header 和 NIS；重定位保留原静止、新初始化结果和新 scan 契约 |
| `src/manager/state_machine.cpp` | 收到、通过门控并融合、健康度是不同事实；last_good 单调，DEGRADED/LOST 由新鲜度和源状态推导。本轮局部 LiDAR phase 不替代全局状态，不证明绝对定位正确 |
| `src/eskf_node.cpp::resetToPose/onRelocalize`、`global_init/src/global_init_node.cpp` | global_init 是显式初始化源；服务成功后才清旧队列、重置 predictor epoch；本轮只增加 recovery_requested 诊断/API，无自动 reset、全局搜索或服务调用 |

### 当前 CUDA covariance 图表的额外核实

当前 `ndt_gpu_matcher.cpp::poseToMatrix` 使用 `Translation * Rx * Ry * Rz`；
`cuda/ndt_linearize.cu` 的 quality kernel 复用该参数化的点Jacobian构造信息。
`align` 把 quality.covariance 原样写入 result，`NdtRegistration::alignCuda` 原样传递，
`applyCudaMeasurementPolicy` 的 native fallback 又直接逐项写入 ROS covariance；
在本次审计的当前源码链路中未见从 RxRyRz 参数图表转 ROS固定轴RPY或ESKF右扰动图表的转换。
这与部分历史研究报告中另行导出的 ROS C6 变换不是同一发布实现。
因此当前 native fallback 的36项必须视为图表未验证的原始元数据；默认 ESKF 忽略它作为R，
本轮仍保留原前端哨兵约定，不擅自改变其数值或重复施加杆臂。

### 研究历史与正式策略隔离

`DelayedReplay::step` 的旧研究路径允许对角 max、covariance_scale、独立 gate R，
FarReference 会先裁剪再更新；RawGateConservative 先用原始创新检查，再按 robust_distance²
膨胀 R，关闭二次 NIS。它是已有研究近似，不代表已证明统计一致或可投产。
`src/periodic_fusion_candidate.cpp` 及 `research/i6_9c_loop10/i8a_periodic_fusion` 的 runner
才构造这些虚拟字段；ROS 正式 onLidar 不构造它们。现有研究目标继续编译/回归，不接入新策略。

`I8A4_RESULTS.md` 明确周期重复使用一条物理观测存在相关信息风险，若干周期候选总体未改善原横向指标，
且 raw-Header 迟到输入有 VIRTUAL_HISTORY_REBUILD_REQUIRED。该报告还撤回将 frontier delta
解释为纯 Joseph 修正的旧表述；本轮诊断分别命名 Header Joseph dp 和 frontier delta。
`audits/mixture_observed_deep_20261031/FINAL_CONCLUSION.md`、
`audits/direct7_sensitivity_20261031/COVARIANCE_FEASIBILITY.md` 已记录 Native/混合信息/Censi
在当前有限终止、动态支持和未标定模型下的适用限制；本轮不复活 Native R 或 Hessian 自动映射。

## 架构、时间与接口契约

```text
RegistrationResult（同一次 align 的现有信息）
  ├─ 原 PoseWithCovarianceStamped → legacy adapter（默认）
  └─ 可选 LidarMatch.idl（pose 原Header + 物理ID + backend + presence flags）
          ↓ 二选一订阅，绝不同时融合
LidarPoseAdapter → LidarPoseMeasurement（Eigen-only；optional 区分缺失/无效）
          ↓ SensorEvent 原Header，payload 随历史保存
DelayedReplay::Snapshot {Estimate, held IMU, LidarObservationManager::State}
          ↓ 历史先验下 evaluate + raw physical/reference gate
LidarObservationManager（轻量质量判定/协方差/局部生命周期）
          ↓ A*r, A*H, A*R*Aᵀ；按实际 n 选择99.9%卡方门
josephUpdate → Header dp/K/P → 后缀重传播 → 正式100Hz输出（原机制）
          ↓ 原Header逐帧诊断 + 现有健康摘要/恢复请求
```

`LidarPoseMeasurement` 保留原 Header stamp/frame、source-local observation_id、base位姿、原36协方差，
matcher_valid/converged 和各项 optional metrics。没有值是缺失；显式 NaN/非法范围是无效；
零 Fitness 只有在 presence=true 且 backend 契约允许时才有意义。
同一 producer 的重发通过原 Header 去重；observation_id 用于诊断，重启后不靠单独帧号认定新信息。
当前 frontend 无可靠 coverage/统一 inlier_ratio，保留 optional 扩展接口但不伪造值。
对应数因 CPU 与 CUDA 的统计不同只记录；未开启共用数量阈值。
GICP 可通过同一原子 envelope/核心 measurement 使用 `gicp_mse`，本轮无新增 GICP ROS matcher。

旧 Pose 话题在 quality_adaptive 下缺少 quality，明确 DEGRADED，使用有限基础R膨胀；
只有明确选择 backend、消息有该 backend 的有效 Fitness、matcher_valid/converged 为真，才允许 GOOD。
CUDA native normalized score 不进入低分更好的 MSE 阈值；PCL fit 未完整时不可冒充可用。
拒绝从消息 covariance 推断几何可信度或直接构造实际 R。

`reliable_projection` 的每行是 `[map dp, prior-body right dtheta]` 残差空间的独立基；
必须1..6行、6列、有限且行正交归一。分量选择是单位矩阵选行的特例。
调用方必须先完成量纲、图表/参考系和随历史先验旋转的转换；本轮不从 ROS/Hessian 自动生成。
`direction_inflation` 是同一残差坐标的相对方向倍率，不是 native 特征值；显式开关关闭时两类元数据均无效。
基础纵横向方差若启用 position_in_body，使用历史 `x.R` 全姿态将位置块转到 map，姿态块本来就处于右扰动 chart。
原 ROS fixed-axis RPY covariance 与配准切空间 covariance 都只存原值，不作未经证明的姿态转换。
完整6×6 R/r/H 数学接口已支持；YAML 基础模型目前为位置/姿态各三方向方差，不开放任意跨位置姿态相关参数。

质量为固定匹配属性加确定性协方差策略；创新不是匹配器可靠性标签，在历史先验处重新判断。
局部生命周期 State 与 Estimate 一起进入 Snapshot；重传播不会推进当前外部计数器。
正常 GOOD 连续跟踪不加恢复等待；interruption 由原Header间隔判定，接收时间不进入 Replay 决策。
`recovery_confirmations>0` 时异常/中断后需唯一 GOOD 观测达到次数，之前为 CONFIRMING，不更新。
`recovery_scale>1` 可对恢复后第一条真正接纳 GOOD 观测有限膨胀，下一条连续正常观测回基础R；默认1关闭。
它是有界单观测恢复实验选项，不是数秒平滑。持续 GOOD 被原始门拒绝保持 GOOD 标签，
达到 rejected_good_request 后锁存 recovery_requested；只请求人工/外部处理，不放宽门或重置滤波器。
reset/relocalize 清该请求；连续匹配或连续接纳不证明全局分支正确。

## 门控和诊断语义

非 legacy 模式：匹配有效性 → 完整原始6D物理门 → 可选固定参考6D门 → 恢复确认 →
有界实际R/有效子空间 → 实际模型标准NIS/Joseph。参考门使用 frozen `.25 m²/1° std`，
计算 `r_rawᵀ(H_full P H_fullᵀ+R_reference)⁻¹r_raw`，即使更新仅一个方向也检查完整原始观测。
它称 reference_statistic，不解释为自适应实际模型 NIS。实际 NIS 使用投影后的 r/H/R。
`fixed_reference_gate=false` 仅为隔离实验提供接口，物理门仍在；研究 residual clipping 不进入新模式。

`/localization/eskf/lidar_observation` 为 opt-in DiagnosticArray，可由后续 rosbag2 记录。
Header=原观测 Header，matrix 值以17位文本输出；包含ID、backend、有效标记/分数、quality/reason、
base/input/update/reference R、A、维数、raw创新、实际NIS/参考统计量、K、Header Joseph地图/车体dp、
前后 frontier 时间以及含传播/后缀重算的 frontier_delta。无历史先验的 adapter/init 拒绝明确标记不可用，
不填零冒充有效NIS。aggregate `/diagnostics` 同时提供局部 phase/recovery_requested，观测断流时也可报告 INTERRUPTED。

Header Joseph dp 是 IMU原点在该观测时刻的修正，车体系用更新前完整姿态旋转；不是后轴/重心位移。
frontier_delta 包含推进时间和所有重算事件，不能解释为纯该观测增益。该诊断只对本次提交事件输出，
后续迟到事件可能修订早先事件的历史接纳结果；完整最终历史分析须按ID结合事件流重算，不能累计旧逐帧接纳为不可变真值。
诊断默认关闭；开启后小矩阵/文本序列化存在开销，未做实时性能验收。

## YAML 参数与 A/R1/R2/R3

正式默认完整配置见 `config/eskf_localizer.yaml`。下面参数均只在启动读取；运行期修改 `lidar.*`
会被明确拒绝，必须在新 epoch 重启。原 source enable 仍由现有 mode manager 管理。

| 参数 | 默认/范围/单位 | 作用 |
|---|---|---|
| mode | legacy_fixed / calibrated_fixed / quality_adaptive | legacy 完全沿旧数值/有效性路径；calibrated 用独立基础方差；adaptive 再按质量有界降权 |
| atomic_input / atomic_topic | false / `/localization/lidar_match` | 二选一入口；front `publish_atomic_match=false`，通过 ROS参数显式开启，`atomic_match_topic` 同名 |
| diagnostics | false | 逐帧开关；现有低开销健康摘要保留 |
| position_variance_m2 | [.25,.25,.25]，有限正 | 位置三轴**方差**；R1候选 [.05,.05,.25] 仅实验起点 |
| attitude_stddev_deg | [1,1,1]，有限正 | **标准差**；入核心平方并转 rad²；未调其他姿态观测或 Q |
| position_floor_m2 / ceiling_m2 | .0001 / 25，0<floor≤ceiling | 位置同单位块特征值上下限 |
| attitude_floor_rad2 / ceiling_rad2 | 1e-8 / .1，0<floor≤ceiling | 姿态同单位块上下限 |
| degraded_scale / maximum_scale | 3 / 5，1≤degraded≤max | 相对基础R的有限膨胀预算，方向与质量共享预算 |
| recovery_scale | 1，1≤值≤maximum_scale | 恢复首条GOOD权重；1关闭，无正常跟踪衰减 |
| position_in_body | false | 基础位置三方差按历史完整姿态转地图 |
| enable_subspace / enable_direction_weights | false / false | 只开放明确提供的几何元数据；当前ROS envelope不携带几何，因此不会自动启用推断 |
| fixed_reference_gate | true | 完整原始6D固定参考门，与实际更新R分离 |
| fitness_backend | 空；cpu_ndt_omp/cuda_ndt_pcl_fit/gicp_mse | 空表示不启用分数分档；不同backend不混用绝对分数 |
| fitness_good_max_m2 / fitness_suspect_min_m2 | 4 / 10；0<good<suspect | 实验MSE阈值，≤good为GOOD，≥suspect为SUSPECT，中间DEGRADED；未验证，不是生产阈值 |
| interruption_ms | 500；(0,60000] | Header间断阈值，不是500ms Replay horizon 的替代 |
| recovery_confirmations | 0；[0,100] | 0无额外确认等待；其它为唯一物理GOOD计数 |
| rejected_good_request | 3；[1,1000] | 连续GOOD创新拒绝后的恢复请求门槛，不重分类为传感器故障 |

`config/i8p2_{A,R1,R2,R3}.yaml` 是覆盖正式完整YAML的**第二份参数文件**：
A保留 .25；R1独立固定 .05/.05/.25；R2自适应但 backend 为空，缺质量保守降权；
R3预留方向实验，默认同R2且方向开关仍关闭。后续必须先明确后端/几何来源再启用，不能认为当前R3已具备可靠退化检测。
所有候选没有数据优越性结论。未更改IMU Q、原始Kistler vx/vy R、Wheel仲裁、NDT seed、deskew、TF、初始化或100Hz正式输出策略。

## 完成度与剩余风险

已实现：三模式、基础参数/上下限、质量缺失/无效区分、backend限定MSE分档、原子结果链路、
完整原始门与实际R隔离、方向权重/可靠子空间数学、n维NIS、Replay快照生命周期、
可选单观测恢复权重/确认、恢复请求、逐帧/中断诊断、legacy兼容测试。

calibrated_fixed 同样将缺失质量分类为 DEGRADED，但不因此改变固定R；legacy 诊断标为 UNASSESSED_LEGACY，表示绕过新增质量分类。

只完成接口：可靠几何子空间来源、coverage/inlier ratio统一语义、GICP ROS生产方、任意6×6基础相关参数。
默认关闭：新自适应模式、原子输入/发布、逐帧诊断、方向权重、子空间；恢复首观测额外膨胀和确认等待默认无效。
未实现：自动重定位、多初值、全局reset、周期虚拟测量、分步修正、输出反馈平滑。

风险：Fitness分档和R数值未标定，局部质量不能识别全部错误分支；固定参考门可能持续拒绝正确大创新，
本轮只显式请求恢复。姿态残差仍沿用基线小角度近似。真实断流/恢复、乱序并发负载、
原子ROS接线、时延、100Hz闭环性能与真实定位精度都必须后续单独验收。
新 LidarMatch 接口使 lidar_ndt 增加对 eskf_localizer 消息包的编译依赖，需要先构建 ESKF；
未拆成新的接口包以控制本轮改动规模。父工作区已有修改未混入外部提交。

编译与测试的最终证据、逐文件清单及归档/commit信息见 `I8P2_VALIDATION.md`。
