# 当前本地代码与完整数据链审查

## 1. 身份与边界

研究仓库 `/home/ltc/flyagle/eskf_localizer` HEAD 为 `39f7d71cf9938e0775e30e512472f6a8a616c648`；有既有未提交修改：`.gitignore`、`AGENTS.md`、`docs/SIM7_RESULTS.md`、ESKF node/state_estimator/SIM8 supervisor 头与源文件、`src/delayed_replay.cpp`、`test_core.cpp`、`test_sim8_c1.cpp`，另有未跟踪 `.vscode/`。这些内容作为实际基线，不用 GitHub HEAD 代替。完整逐文件身份见 [manifest](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/baseline_manifest.json>)。没有清理、stash、reset、commit 或 push。

本轮实际阅读三层源码：研究 ESKF；研究 `experimental/lidar_ros` ROS 前端副本；生产只读 `/home/ltc/flyagle/auto-eagle/src/a2rl_localization` 中 deskew、NDT/ndt_gpu、EKF/converter/base_observer 与 `a2rl_3rdparty/ndt_omp`。研究 overlay 起源见 [I10_ORIGIN](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/I10_ORIGIN.md>)。它有 config_file、atomic、capture、GICP 研究接口，不能假装生产副本已具备完全相同接口。

## 2. 默认配置不是历史运行配置

| 层 | 核对的实际值 / 行为 | 必须区分 |
|---|---|---|
| 研究默认 ESKF YAML | `lidar.mode=legacy_fixed`，atomic=false，fitness_backend 空；fixed R 0.25 m² 与 (1°)²；方向/subspace 关；formal_100hz=true、output.mode=A | [ESKF 默认 YAML](</home/ltc/flyagle/eskf_localizer/config/eskf_localizer.yaml:13>)；C++ formal_100hz 默认 false，launch 加载 YAML 后才为 true |
| C++ 未写入 YAML 的默认 | monitor=false；sim8.enable=false；anchor=false；bounded inflation 需显式模式；低速 reliability_first=false | [SIM-8 默认关闭参数](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:117>)；编译进库不等于运行启用 |
| 研究前端 YAML | GPU=true、map_1224；leaf=.8 m、resolution=1.5 m、max35、epsilon=.01、step=.2，DIRECT7 | 本轮研究目标 OMP，需要显式冻结完整运行 YAML，不能靠默认启动 |
| SIM-1 B 正常基线 | calibrated_fixed、atomic=true、fitness_backend 空、OMP、yas_north_0911、Seed=`/localization/eskf/seed_odom`；10 Hz | [冻结配置](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../SIM-1/eskf_ndt_omp_full2/eskf.yaml>)、[NDT配置](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../SIM-1/eskf_ndt_omp_full2/ndt.yaml>) |
| SIM-8B Loop44 B0/M1/M2 | B0 原配置未启用 managed；M1 启用 managed 拒绝；M2 anchor 研究臂 | 是三个配置，不是当前默认功能；结论继承 NO-GO |
| 可执行/库身份 | SIM-8B CMake 依赖生产 install 的 ndt_omp；前端源在外置 `frontend_src/lidar_ndt` | build cache 只能证明编译绑定，正式复现实验还需运行时库路径/哈希；本轮没启动旧二进制 |

CPU `alignCpu` 内部命名 `cpu_ndt_omp`，但研究 `ndt_process` 最后改为 selected backend `ndt_omp`（[最终 backend 标识覆盖](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_process.cpp:368>)）。managed 的 backend 是**字符串精确匹配**，二者不能自动视为同一。生产直接 wrapper、历史 CUDA `cuda_ndt`/研究 selector `ndt_cuda` 也须逐条核实；配置合法不代表能激活。

## 3. 前端数据链

| 顺序 | 文件 / 类 / 函数 | 输入 → 输出、时间语义与关键配置 |
|---|---|---|
| 三 LiDAR 同步 | [LidarDeskew::lidar_callback](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:283>)；构造 `ApproximateEpsilonTime` | front/left/right PointCloud2；同步容差10 ms、queue10；三路同时才能触发。它检查 Header 接近，不证明扫描内部没有缺块 |
| 逐点时间与扫描缓存 | `decode_cloud`；[LidarDeskew::process_pending_scans](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:334>) | point `timestamp` 按秒解释，Header 加逐点时间形成覆盖；三个扫描最小起点/最大终点；需 pose 历史包围整个范围，buffer3、pose2000；旧于历史即丢弃，晚于最新 pose 则等待 |
| 独立 deskew 运动 | [LidarPoseEstimation](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_pose_estimation.cpp:41>) | Bosch IMU、Kistler、EAV26 Wheel，局部 AHRS/运动积分，每 IMU Header 发布 odom→base pose；外参与速度杆臂、超时与源混合独立于 ESKF。不能当作独立于 IMU/Kistler 的新观测 |
| GPU deskew/融合 | [LidarDeskew::deskew_and_publish](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:363>)；`deskew_cuda.cu::deskew_kernel` | `T_ref⁻¹ T_body(t_i) T_body_lidar p_i`，SLERP/平移插值；统一三云最晚 scan_end，输出 Header=scan_end、frame=base_link；**仅 XYZI 16 bytes/point**，不保留来源 LiDAR、ring、逐点时刻 |
| ROS 接收/排队 | `NDTComponent::FusionLidarCallback`、`matchThreadFunc`；`frame_execution.h` | callback 放 latest-frame mailbox；工作线程取 scan，过载会替换待处理帧并计 drops，不能假设每输入都求解 |
| Seed 对齐 | [NDTComponent::GetNearestPosData](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:699>)、[NDTComponent::prepareFrameContext](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:782>) | 从 configured EKF/Common 的传感器 Header 有序表取最近一个，不插值；before/after 都可选，平局选 after；\|dt\|≤.12 s。Seed 可能晚于 scan Header，并非严格 scan-time 因果 prior |
| 地图索引 | [LocalMapManager::initialize](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/local_map_manager.cpp:207>)；`SparseGridMapStorage` | PCD 有限点→全图一次 VoxelGrid(.8m)→20m XY 稀疏栅格；保留点，非 NDT Gaussian 索引 |
| 局部地图 | [LocalMapManager::buildSnapshotFromPose](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/local_map_manager.cpp:390>)、`workerLoop/shouldUpdateLocalMap` | 同一 Seed 提交地图中心，移动≥10m异步重建；默认圆柱R120m、相对Z[-10,30]；box400×400为替代。immutable snapshot/version，已有旧 snapshot 立即用，首帧最多等200ms，地图中心未必等于当前 Seed |
| 源预处理 | [NDTProcess::preprocessPointCloud](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_process.cpp:239>) | fused base cloud→CropBox x±100、y±35、z[1,15]→VoxelGrid(.8m)→RandomSample最多5000（显式 mt19937 seed）；discard 点布局和多源 provenance。固定输入需保存预处理前/后身份及随机种子 |
| CPU target 缓存 | [NdtRegistration::Impl::alignCpu](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_registration.cpp:175>) | map pointer/version 变化才 setInputTarget；在新的 local target 上构 Gaussian 和 PCL kd-tree；target_changed 不仅看点数 |
| NDT | [NDT-OMP::computeTransformation](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:85>)、[NDT-OMP 点与多 Gaussian 累积](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:296>)、[NDT-OMP::updateDerivatives](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:657>) | source point 在当前位姿变换后找 DIRECT7 有效 Gaussian，累加指数 score/g/H，SVD Newton 方向，Euler RxRyRz 参数加法；见下一节 |
| 位姿坐标/发布 | `NDTProcess::ndtMatchWithTarget`、[NDTComponent::finalizeFrame](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:899>) | PCD←base 的 final 经 PCM→ENU 平移；pose Header 保留 scan 时间、frame map。valid 用 Match 位姿，失败输出当前 Seed 与 sentinel covariance；atomic 保留 matcher_valid/converged，而 published pose 可能已是 fallback |
| 质量与 covariance | [CPU 发布有效性与伪 covariance](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/include/lidar_ndt/measurement_policy.h:49>)、[LidarMatch IDL](</home/ltc/flyagle/eskf_localizer/msg/LidarMatch.idl:6>) | CPU valid=converged且fitness finite；输出 XYZ=F、角=.5F，为 legacy proxy。atomic字段仅 pose、id、backend、valid、converged、fitness、score、correspondence availability/count |

生产源码当前HEAD为 `dfea88095206855562aa6f49d922d5c477f80eb2` 加既有工作树；只读上下文哈希在manifest中。

早期 `lidar_fusion_undistorition*` 与现用 `lidar_deskew`、SIM-1 单独无逐点时间的仿真 fusion 是不同预处理。SIM-2 FAR 的内部 undistort 关闭；不能把原论文 deskew 消融直接归给这次运行。

## 4. OMP 实际优化行为

[NDT-OMP::computeTransformation](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:85>) 的 Gaussian score 为 `S=Σ_i Σ_v -d1 exp[-d2 (Tp_i-μ_v)ᵀ C_v⁻¹(Tp_i-μ_v)/2]`，有效 v 来自 DIRECT7。常数依赖 resolution 与 outlier_ratio=.55；不是对点最近邻平方距离的最小化。一个 source 可命中多个 Gaussian，pair 数不等于有效 source 点数。

Gaussian 建图有 min_points、特征值下限等正则，原始矩阵并非传感器定位噪声。[体素 Gaussian 构造](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/voxel_grid_covariance_omp_impl.hpp:296>)。点数/空间分布变化会同时改变匹配权重与可用支持，不能用更多 Gaussian 推断更准确。

`computeTransformation` 先求 `Hδ=-g`，归一化方向，调用 `computeStepLengthMT`。**当前 constructor 设 `params_.use_line_search=false`，wrapper 未将其打开**；该函数仍执行初始 clamped step 与一次导数重算，More-Thuente 的反复试探循环位于开关内部（[NDT-OMP MT 循环开关](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:995>)）。研究 YAML 的 `ndt_line_search_mode=gll` 主要配置 CUDA 后端；CPU 打印相同字符串不能证明 GLL 正在用。

停止条件含零步/NaN 处理、`nr_iterations_ > max_iterations` 或迭代后 |step|<epsilon；到迭代上限也可设置 `converged=true`，和 CUDA 的 MAX_ITERATIONS=false 不是同义。epsilon/step 是混合米/弧度6维参数范数，不能称严格平移收敛阈值。SIM-0实际最大19次，没有触及35，当前统计不依赖上限行为。OMP `getHessian/getFinalTransformationArray` 存在，但 wrapper 没有传出；零步早返回也必须核实 getter 是否对应当前帧，不能一加接口便认定数据有效。

## 5. ESKF 更新与闭环

| 环节 | 实现入口 | 实际语义 |
|---|---|---|
| Adapter | [EskfNode::onLidar](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:1664>)→[LidarPoseAdapter::convertPose](</home/ltc/flyagle/eskf_localizer/src/adapters/lidar_pose_adapter.cpp:20>) | map、正 Header、有限位姿/合法四元数；legacy covariance 对角>0且XYZ<100、角<50，SIM8 sentinel substitution研究项默认关。完整 input covariance留 provenance，**从未直接成为 R** |
| typed Measurement | `LidarPoseMeasurement`、[LidarMatch IDL](</home/ltc/flyagle/eskf_localizer/msg/LidarMatch.idl:6>) | 可以表达 optional covariance/subspace/inlier/coverage，但当前 IDL/adapter只传一小部分；成员存在≠上游提供 |
| 质量预判 | [LidarObservationManager::evaluate](</home/ltc/flyagle/eskf_localizer/src/manager/lidar_observation_manager.cpp:65>) | LegacyFixed早返回固定R/GOOD；managed才核对valid/converged/score、backend和4/10；10以上suspect不可用，4以下good，中间degraded。calibrated_fixed和quality_adaptive的分类可相同，R行为不同 |
| 观测模型 | [LidarPoseObservation::linearize](</home/ltc/flyagle/eskf_localizer/src/measurements/lidar_pose.cpp:39>) | 状态IMU原点，base预测 `p_b=p_i-R l_bi`；r位置=`z_p-p_b`，姿态=`Log(R_priorᵀR_match)`；H的p列I、姿态列 `R[l]×`，姿态右切块I；含杆臂耦合 |
| 门控 | [LidarObservationManager::update](</home/ltc/flyagle/eskf_localizer/src/manager/lidar_observation_manager.cpp:144>)、[LidarPoseObservation::physicalGate](</home/ltc/flyagle/eskf_localizer/src/measurements/lidar_pose.cpp:17>) | 固定物理5m/5°；可选reference R门、实际R NIS，6D阈22.457744；拒绝提交事件时间但不修正。状态Phase描述历史，不是匹配绝对正确性标签 |
| 更新 | [josephUpdate](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_filter.cpp:22>) | `S=HPHᵀ+R`、`K=PHᵀS⁻¹`，δ=Kr；Joseph + SO(3) reset transport，姿态/偏置更新域限制；LiDAR位置/姿态可经交叉K改变速度/bg/ba |
| 传播 | [propagate](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/imu_propagation.cpp:17>) | 15D [dp,dv,dθ,dbg,dba]，p/v在map，R为body→map右扰动；中点姿态求 specific force、重力，Header dt，最大单步25ms，白噪声与bias RW离散化 |
| 迟到观测 | [DelayedReplay::ingest](</home/ltc/flyagle/eskf_localizer/src/delayed_replay.cpp:575>)、`DelayedReplay::step` | 默认500ms保留区；排序Header、同Header IMU优先后按id；Header/source去重；回滚前checkpoint并重算后缀；不能跨无合法IMU区间；`accepted`可能仅表示提交成功，`measurement_accepted`才是融合 |
| 最终决策 | [StateEstimator::reconcileRevisions](</home/ltc/flyagle/eskf_localizer/src/state_estimator.cpp:595>) | 后缀 ACCEPT/REJECT 可以被迟到事件修订；reconcile修复derived health/fusion cache；首次callback统计不可当committed历史 |
| 输出/下一Seed | [OutputAdapter::publishSeed](</home/ltc/flyagle/eskf_localizer/src/adapters/output_adapter.cpp:64>)、[IMU Header 驱动的 Seed / 100 Hz 输出](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:1419>) | 选定IMU Header跨10ms槽位发布Seed；formal100Hz也由IMU推进，无数据则无新槽。output.mode A直接使用后验；其他平滑候选不是默认。Seed内状态独立于formal激活门可供前端使用 |

`OutputAdapter` 中 pose_prediction 与 compatibility twist不是额外独立传感器。默认 YAML 将 ESKF prediction 指向 `/localization/eskf/prediction`，当前生产 deskew默认用 `/localization/deskew/pose` 的独立估计器；要以实际launch/remap判断，不能据C++默认topic把它画成同一个反馈通路。

完整反馈：IMU/速度→causal传播→Seed采样/nearest Header→ROI与NDT→atomic→Header更新/Replay→posterior→下一Seed。某次R/准入改变后，后续Map center、point association、优化路径都可能改变，固定观测结果不能自动外推真实闭环。

## 6. 生产 EKF 的必要对照

复用并定点核对 [I10 E1](</home/ltc/flyagle/eskf_localizer/docs/i10p3/EKF_COMPARISON.md>)：生产平面主状态 `[x,y,yaw,yaw_bias,vx,wz]`，独立1D z/roll/pitch；converter输入到 `(vx,wz)`，不直接观测vy；LiDAR主要XY/Yaw，callback covariance分支缩放与5步smoothing。ESKF直接接raw Bosch/Kistler/Wheel、6D pose、vy与姿态/重力耦合。故横向收益既可能来自vy/预处理/配置，也可能来自状态模型；SIM-1系统比较不能分离这些因素。

历史small_gicp静止分支的错误Roll经重力影响横向速度/位置；Wheel只观测body x，不能限制y/z。这是已观察机制，不应以“生产轨迹更平滑”证明生产绝对正确。Loop7低速Wheel风险继承索引结论，本轮不重读bag、不改仲裁。

## 7. 必须补证而非推断的事项

当前源码静态审查不能证明部署中的二进制与之逐字一致。未来实验前记录 config_file真实生效、map SHA、ndt_omp include/library路径、编译开关、runtime backend、预处理/随机数、线程CPU affinity及进程命令；对每个统计维度保存 availability。特别保留 nearest Seed Header与scan Header的差，记录**首次消费时刻 prior**；事后 `atAfterEvents` 已含后续迟到更新，不能用作前端因果输入。
