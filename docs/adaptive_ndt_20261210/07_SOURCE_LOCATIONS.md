# 已核对源码与版本定位

行号按2026-12-10本地实际工作树自动解析；这些是本报告的源码证据，不是仅凭文件名推断。后续文件修改会使行号变化，应以manifest SHA和函数名再核对。

- KISS: `1ffa7d7512f10bfc8b1185095011fa31184019e3`，源码 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp`。
- LIOEKF: `5a76a92cde8054c0b3456adeab664de2e7167e5b`，源码 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF`。
- MAD: `cb47d832164a9404b1ffa3a48e1777c579287c81`，源码 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp`。
- FAR: `ef20510316ad1f8dbf2e428e4a193f700493eccd`，源码 `/home/ltc/flyagle/3rd_party/FAR-LIO`。

| ID | 文件 / 函数 | 核对行 |
|---|---|---|
| C01 | [EskfNode::onLidar](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:1664>) | 1664 |
| C02 | [LidarPoseAdapter::convertPose](</home/ltc/flyagle/eskf_localizer/src/adapters/lidar_pose_adapter.cpp:20>) | 20 |
| C03 | [LidarObservationManager::evaluate](</home/ltc/flyagle/eskf_localizer/src/manager/lidar_observation_manager.cpp:65>) | 65 |
| C04 | [LidarObservationManager::update](</home/ltc/flyagle/eskf_localizer/src/manager/lidar_observation_manager.cpp:144>) | 144 |
| C05 | [LidarPoseObservation::linearize](</home/ltc/flyagle/eskf_localizer/src/measurements/lidar_pose.cpp:39>) | 39 |
| C06 | [LidarPoseObservation::physicalGate](</home/ltc/flyagle/eskf_localizer/src/measurements/lidar_pose.cpp:17>) | 17 |
| C07 | [josephUpdate](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_filter.cpp:22>) | 22 |
| C08 | [propagate](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/imu_propagation.cpp:17>) | 17 |
| C09 | [DelayedReplay::ingest](</home/ltc/flyagle/eskf_localizer/src/delayed_replay.cpp:575>) | 575 |
| C10 | [DelayedReplay::at](</home/ltc/flyagle/eskf_localizer/src/delayed_replay.cpp:743>) | 743 |
| C11 | [OutputAdapter::publishSeed](</home/ltc/flyagle/eskf_localizer/src/adapters/output_adapter.cpp:64>) | 64 |
| C12 | [IMU Header 驱动的 Seed / 100 Hz 输出](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:1419>) | 1419 |
| C13 | [VelocityInputManager](</home/ltc/flyagle/eskf_localizer/src/manager/velocity_input_manager.cpp:8>) | 8 |
| C14 | [StateEstimator::reconcileRevisions](</home/ltc/flyagle/eskf_localizer/src/state_estimator.cpp:595>) | 595 |
| C15 | [LidarMatch IDL](</home/ltc/flyagle/eskf_localizer/msg/LidarMatch.idl:6>) | 6 |
| C16 | [ESKF 默认 YAML](</home/ltc/flyagle/eskf_localizer/config/eskf_localizer.yaml:13>) | 13 |
| C17 | [SIM-8 默认关闭参数](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:117>) | 117 |
| N01 | [NDTProcess::preprocessPointCloud](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_process.cpp:239>) | 239 |
| N02 | [NdtRegistration::Impl::alignCpu](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_registration.cpp:175>) | 175 |
| N03 | [最终 backend 标识覆盖](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_process.cpp:368>) | 368 |
| N04 | [NDTComponent::prepareFrameContext](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:782>) | 782 |
| N05 | [NDTComponent::finalizeFrame](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:899>) | 899 |
| N06 | [NDTComponent::GetNearestPosData](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_component_node.cpp:699>) | 699 |
| N07 | [LocalMapManager::initialize](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/local_map_manager.cpp:207>) | 207 |
| N08 | [LocalMapManager::buildSnapshotFromPose](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/local_map_manager.cpp:390>) | 390 |
| N09 | [CPU 发布有效性与伪 covariance](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/include/lidar_ndt/measurement_policy.h:49>) | 49 |
| N10 | [ResearchSnapshotCapture](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/include/lidar_ndt/research_snapshot_capture.h:24>) | 24 |
| N11 | [I10 FAR-GICP 独立适配器](</home/ltc/flyagle/eskf_localizer/experimental/lidar/src/far_gicp.cu:29>) | 29 |
| N12 | [fixed_frontend_compare](</home/ltc/flyagle/eskf_localizer/research/i10p5/fixed_frontend_compare.cpp:56>) | 56 |
| O01 | [NDT-OMP::computeTransformation](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:85>) | 85 |
| O02 | [NDT-OMP 点与多 Gaussian 累积](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:296>) | 296 |
| O03 | [NDT-OMP::updateDerivatives](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:657>) | 657 |
| O04 | [NDT-OMP MT 循环开关](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:995>) | 995 |
| O05 | [体素 Gaussian 构造](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/voxel_grid_covariance_omp_impl.hpp:296>) | 296 |
| O06 | [PCL::getFitnessScore](</usr/include/pcl-1.14/pcl/registration/impl/registration.hpp:134>) | 134 |
| D01 | [LidarDeskew::lidar_callback](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:283>) | 283 |
| D02 | [LidarDeskew::process_pending_scans](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:334>) | 334 |
| D03 | [LidarDeskew::deskew_and_publish](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_deskew.cpp:363>) | 363 |
| D04 | [LidarPoseEstimation](</home/ltc/flyagle/auto-eagle/src/a2rl_localization/lidar_deskew/src/lidar_pose_estimation.cpp:41>) | 41 |
| K01 | [KISS AdaptiveThreshold](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Threshold.cpp:30>) | 30 |
| K02 | [KISS RegisterFrame](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/pipeline/KissICP.cpp:35>) | 35 |
| K03 | [KISS BuildLinearSystem](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Registration.cpp:80>) | 80 |
| K04 | [KISS Preprocessor::Preprocess](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Preprocessing.cpp:40>) | 40 |
| K05 | [KISS VoxelHashMap::GetClosestNeighbor](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/VoxelHashMap.cpp:46>) | 46 |
| F01 | [FAR AdaptiveThreshold::set_model_deviation](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/threshold_handler/include/threshold_handler/adaptive_threshold.hpp:55>) | 55 |
| F02 | [FAR pipeline 阈值调用链](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/odometry_pipeline/include/odometry_pipeline/odometry_pipeline_impl.hpp:181>) | 181 |
| F03 | [FAR robust_kernel_weight](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/robust_kernel/include/robust_kernel/robust_kernel.hpp:31>) | 31 |
| F04 | [FAR ConstantCovariance](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/covariance_handler/include/covariance_handler/constant_covariance.hpp:52>) | 52 |
| F05 | [FAR CUDA_GICP_EXT 编译期类型](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/base/odometry_types/include/odometry_types/odometry_config.hpp:198>) | 198 |
| F06 | [FAR Gauss-Newton 求解](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/registration_handler/include/registration_handler/registration_handler_base.hpp:282>) | 282 |
| L01 | [LIO-EKF::statePropagation](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:224>) | 224 |
| L02 | [LIO-EKF::lidarUpdate](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:302>) | 302 |
| L03 | [LIO-EKF sigma-point 尺度传播](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/unscendent_transform.hpp:80>) | 80 |
| L04 | [LIO-EKF::ekfPredict](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:433>) | 433 |
| L05 | [LIO-EKF::stateFeedback](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:473>) | 473 |
| M01 | [MADtree::build](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/tools/mad_tree.cpp:47>) | 47 |
| M02 | [MADtree::bestMatchingLeafFast](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/tools/mad_tree.cpp:144>) | 144 |
| M03 | [MADicp::update](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/mad_icp.cpp:74>) | 74 |
| M04 | [MADicp::errorAndJacobian](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/mad_icp.cpp:59>) | 59 |
| M05 | [MAD Pipeline::compute](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/pipeline.cpp:125>) | 125 |

源码SHA见 [baseline_manifest.json](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/baseline_manifest.json>)。参考工程下载不等于已构建或在A2RL验证。
