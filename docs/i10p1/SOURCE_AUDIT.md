# I10-P1 源码审计（2026-12-05）

基线外部 ESKF `6718a55d5a84bbc5dbda48fb0a79f9c5d49d1522`；父 auto-eagle `eskf_test`/`dfea88095206855562aa6f49d922d5c477f80eb2` 有既有用户修改，保留。新分支 `codex/i10p1-gicp-residual`。本轮不读取真实PCD、不播放bag、不进行ROS闭环。

## 固定版本及许可证

| 实际参考 | commit | 许可证 | 适配边界 |
|---|---|---|---|
| auto-eagle 旧 `ndt_test`（本地标签 `archive/ndt_test-2026-12-18`） | `aa50e35467f89b4963f882d1f5abaace46d0ce70` | 项目原有许可 | [I10 保留的 GicpRegistration 源码](../../experimental/lidar/ndt_test/src/gicp_registration.cpp)；[提取与差异记录](../../experimental/lidar/ndt_test/ORIGIN.md) |
| [small_gicp](https://github.com/koide3/small_gicp/tree/fa0cfc983417c044b6036f71dfa448038bb9c820) | `fa0cfc983417c044b6036f71dfa448038bb9c820` | MIT | 原生 GICPFactor、LM、协方差和OMP/TBB |
| [FAR-LIO](https://github.com/TUMFTM/FAR-LIO/tree/ef20510316ad1f8dbf2e428e4a193f700493eccd) | `ef20510316ad1f8dbf2e428e4a193f700493eccd` | Apache-2.0 | 仅 CUDA GICP/Map/Utils；不移植EKF/周期融合/地图更新 |
| [FAST_LIO](https://github.com/hku-mars/FAST_LIO/tree/7cc4175de6f8ba2edf34bab02a42195b141027e9) | `7cc4175de6f8ba2edf34bab02a42195b141027e9` | GPL-2.0 | 源码/论文研究；G3独立推导，不复制其实现/IKFoM |
| FAST_LIO ikd-Tree子模组 | `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4` | GPL-2.0 | 参考，不链接 |
| [fast_gicp](https://github.com/koide3/fast_gicp/tree/0e7ec1441c99f7be453db2ea216d5de029387417) | `0e7ec1441c99f7be453db2ea216d5de029387417` | BSD-3-Clause | FastVGICPCuda补充审计，不新增候选 |

新加卷 `phase_i10p1_gicp_residual_2026-12-05/references` 固定源码。次级依赖：Sophus 1.24.6、robin-map 1.4.0、cuCollections `67110a53135ffdd43814794c6c39751f8d74e080`、param_management `66c1481b16d9a86497751f91b0d048ad8d129921`、time_series_logging `d91a26211bdba041e3e1d329755f2e5697b1db0a`；实际内容指纹见references/manifest.json。系统Eigen3.4、PCL1.14、oneTBB/OpenMP、CUDA12.8.93/GCC13、ROS2 Jazzy。无需ROS1/catkin或FAR整套ROS包。引用的FAST-LIO GPL源码没有进入新库；如未来直接复制，需重新检查分发许可。

## 历史实现与证据

1. 原版 `aa50e354:src/a2rl_localization/lidar_ndt/src/gicp_registration.cpp`（[I10 现有副本](../../experimental/lidar/ndt_test/src/gicp_registration.cpp)） 的 `Impl::alignLocked/buildTree/estimateCovariances/solve` 已包含不可变目标所有权、pointer/version/ROI generation缓存、源缓存、OMP及TBB task_arena、刚体Seed/点数/非有限检查。`ndt_process.cpp` 已有选择器与shadow编排。G1直接提取该类到 `experimental/lidar/ndt_test` 并编译；没有再写另一个求解器。新增仅原生Hessian诊断导出、统一Header元数据和资源接口。ROS路径直接传原有PCL shared_ptr，避免测试用Eigen适配的来回转换。原生small_gicp仍是原数学目标；不启用旧small_vgicp/FAST_VGICP候选、不搬shadow并行帧。
2. G2历史目录 `/media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/phases/phase_gicp15d_pipeline/g2_closed_loop/` 的lap_g0_summary记录1468帧、1401次延迟15D更新、67次无收敛，wall P50/P95/P99/max 20.123/30.356/47.047/117.293ms。它明确标记actual_small_gicp=true、actual_CUDA=false（仅Deskew用CUDA），不是本轮G2 CUDA候选。旧工程R被标UNQUALIFIED，不搬它的R或“已验证实时”结论。
3. `audits/i6_8_small_gicp_8threads/scripts/small_threads.cpp` 实际分别计时目标tree/cov、源tree/cov和align；TBB arena控制线程数，缓存map_id目标。长尾可能来自源每帧KD树/KNN协方差、反复对应查询/迭代、ROI目标重建及调度竞争；只看align均值不能定位原因。该脚本和ndt_test适配可复用；本轮未重跑旧数据或认定最优线程数。
4. `/media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/phases/phase_bg_far_lio/c4/reports_final/FINAL_CONCLUSION.md` 和 `LOOP44_1013_FAILURE_RECONSTRUCTION.md` 记录正确/错误分支切换、地图支撑及重复观测收缩问题；这属于历史报告证据，不把历史标签当独立真值，也不移植同物理观测重复融合。
5. BD归档 `repository/src/geometry_ieskf/seeded_geometry.py::SeededUpdate.correct` 真正保持P0，`chart_map`把当前切空间映射回先验；其中此类实验返回P0且`covariance_updates=0`，不能直接当作本轮完整IESKF后验。BD的`geometry.py`、`objective.py`及实验P0_HISTORICAL_EVIDENCE说明了旧人工谱/Huber/约束策略；本轮不复活这些实验参数。历史G2目录未含独立实现源码，已结合其输入hash、摘要与BD共享实现审查，保留来源边界。

## small_gicp 实际源码链路

- `include/small_gicp/util/normal_estimation.hpp::estimate_local_features/CovarianceSetter::set`：KNN局部统计、特征向量，原生谱固定为(1e-3,1,1)；不足5邻居设identity。这本身就是算法原生协方差策略，不是原始PCA特征值，不能声称“没有任何正则化”。本轮不叠加新的谱修正。
- `ann/kdtree_omp.hpp`、`kdtree_tbb.hpp`、`normal_estimation_omp/tbb.hpp` 与 `registration/reduction_omp/tbb.hpp`：建树、逐点特征与累积可并行。TBB task_arena限制并行域，OMP reduction使用明确线程数；注册帧串行。旧OMP以外的PCL voxel下采样仍按ndt_test实现，leaf=0保持上游流水线已预处理点坐标。
- `factors/gicp_factor.hpp::linearize`：源点经T变换后查最近目标点，距离rejector；C=Ct+R Cs Rᵀ，Mahalanobis inverse；r=q-Tp，右SE(3)切空间列顺序rotation/translation。残差精度是点级权重，不是位姿R。
- `registration/optimizer.hpp::LevenbergMarquardtOptimizer::optimize`：每外迭代重线性化，inner loop试探并调整lambda，右乘SE3增量；`TerminationCriteria`判断旋转/平移范数。原生迭代序号从0开始；RegistrationResult H/error通常是最后原生线性化的值，不能假装为完全刷新后的最终H。适配保留其语义，仅诊断输出。

## FAR-LIO CUDA实际源码链路

固定根 `lib_cpp/odometry_cpp/`，不是仅依据README：
- `modules/registration_handler/include/registration_handler/gicp.cuh::GICP::register_frame`：将帧放入frame_map计算normal/cov；`get_cloud`后按Seed变换，调用原生solver。`GICPFactor`用r=frame-map、左SE3顺序translation/rotation，J=[I,-hat(p_world)]，C=map_cov+frame_covᵀ；`cuda_utils::transform_points`同时旋转normal/cov。默认配置`CUDA_GICP_EXT`是10邻居、40点/voxel、CAUCHY核，区别于G1全局KNN20与无Cauchy默认。
- `modules/map_handler/include/map_handler/voxel_hash_map.cuh::search_closest_neighbor_kernel/search_closest_neighbors_kernel`：cuCollections哈希体素；相邻1层27体素内选点，有限邻域候选集合不是全局精确KD KNN；稀疏不足邻居时normal/cov设零。原生factor在cov为零时退到identity精度，而非自动宣称无效/错误匹配。本轮保留并记录此边界。
- `map_utils.cuh::set_normal_covariance_kernel`：同样支持原生SVD谱(1e-3,1,1)、FROBENIUS、MIN_EIGENVALUE；当前适配固定原生默认SVD，没有引入新的额外规则。质量评价不能混用CPU PCL Fitness和FAR目标。
- `registration_handler_base.hpp::solve_gauss_newton/solve_levenbergmarquardt/solver_state/termination_criteria`：GPU归约形成6x6线性系统，CPU Eigen解算并更新；不是整条优化都在GPU。默认GN原样使用，时间预算和step norm停止；有限step/收敛并不证明全局分支。FAR预测来自`odometry_pipeline_impl.hpp`的model get_initial_guess；本轮只传I9历史ESKF Seed，不搬它的预测器。
- `map_handler_base.hpp`、`voxel_hash_map.cuh`与`odometry_pipeline_impl.hpp::register_frame`：上游可在线update_points/地图switch。适配只在目标代际变化add_points，绝不插入匹配后的扫描，不调用update_points，实现固定先验ROI；源frame_map仍每帧清空重算，是原生算法部分。
- CUDA预分配、地图驻留、27体素查询与残差归约带来潜在并行优势；仍存在frame_xyz、get_cloud、host correspondence诊断回传和内部stream.wait/device sync。没有声称每帧零分配、全GPU求解或端到端零拷贝。

### 上游工程补丁

`experimental/lidar/far_lifetime.patch`仅含三类生命周期/接口修复：OdometryBase虚析构保证from_config返回base unique_ptr正确释放派生对象；释放RegistrationHandler error_d及VoxelHashMap三个CUDA计数器；`init_frame_map`内`init(false)`实际把num_threads设0导致TBB abort，改为`init(1,false)`。初次失败日志`logs/lidar_test_before_init_patch.log`保留。没有更改残差、协方差谱、对应关系或优化器参数。构造/销毁与地图切换合成测试通过，不等于长时泄漏验证。

## FastVGICPCuda补充对比

`fast_gicp/cuda/fast_vgicp_cuda.cuh`、`src/fast_gicp/cuda/fast_vgicp_cuda.cu`的target voxelmap/correspondence，及`compute_derivatives.cu`：源点到目标Gaussian voxel，多体素偏移可一对多，目标体素均值/协方差，权重sqrt(n_voxel)。Csource估计可CPU KNN、GPU brute/RBF等；并非FAR“27体素内最近点+局部点协方差”。主机LM/设备归约都有同步边界。不能把fastVGICP、FAR GICP和small_gicp称为数值等价。此版不另加FastVGICP候选。

## FAST-LIO2实际源码与本工程边界

- `src/laserMapping.cpp::h_share_model`把点以offset_R_L_I/offset_T_L_I转至IMU，再s.rot/s.pos到地图；ikdtree.Nearest_Search，NUM_MATCH_POINTS邻居、最远sqdist<=5，`esti_plane(...,0.1)`与s>0.9筛选，h=-点面距离；Jacobian列包含p、右姿态及可估计外参，额外状态由交叉P受约束。
- `include/common_lib.h::esti_plane`邻居平面拟合；本轮G3使用独立PCA平面拟合并检验共线退化/点面距离，设计受启发而非照抄代码或声称完全等价筛选。
- `include/IKFoM_toolkit/esekfom/esekfom.hpp::update_iterated_dyn_share_modified`按m和状态维数选择求解，保持原先验并处理SO3/S2切空间，在最终结束时更新P。其状态含重力S2/外参，不能直接搬进固定重力/固定外参的15D模型。
- [FAST-LIO2论文](https://arxiv.org/abs/2107.06829)是直接点残差与迭代滤波/ikdTree架构参考，本文没有借论文性能数字为当前固定地图系统作认证。


部署修订（用户确认）：所有I10实现、ROS编排与构建入口位于外部`eskf_localizer/experimental`。`experimental/lidar_ros`是原组件源码的冻结研究overlay（仍叫lidar_ndt，接口保持兼容）；原auto-eagle不新增包、不修改源码/配置。`reports/parent_restored_verified.txt`证实父工作区tracked diff和status与I10开始前逐字节一致。运行用原underlay加本轮外部ESKF/前端overlay，路径检查见source_overlay.bash。
