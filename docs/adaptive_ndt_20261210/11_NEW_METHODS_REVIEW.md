# 新型地图匹配与信息融合：论文—源码—当前工程审查

审查日期：2026-12-10。本文是本轮方法与代码证据，**不是算法在 A2RL 上获得精度收益的证明**。实测结论以本轮独立实验报告为准。继承 [E1](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md)、[E1-R](10_E1R_ASSOCIATION_AND_TRANSFER.md)、[既有参考方法](03_REFERENCE_METHODS.md)、[历史继承矩阵](02_EVIDENCE_INHERITANCE.md)，不重复旧回放。

证据标记：**P**=已阅读原论文相应公式/章节；**S**=已阅读官方实现；**E**=作者自己的实验结论；**H**=本项目适配推论/候选，尚需同输入 GT 验证。作者的 odometry/SLAM 榜单不转写为固定地图绝对定位保证。

## 1. 版本与审查范围

官方仓库在外置卷固定版本，完整记录见 [manifest](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/phases/phase_new_methods_2026-12-10/references/review_manifest.json>)。路径根为 `/media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/phases/phase_new_methods_2026-12-10/references/`；没有修改任何参考算法。

| 官方实现 | 本轮固定 commit | 审查落点 |
|---|---|---|
| [fast_gicp](https://github.com/koide3/fast_gicp)（已有本地） | `0e7ec1441c99f7be453db2ea216d5de029387417` | `include/fast_gicp/gicp/{fast_vgicp_voxel.hpp,impl/fast_vgicp_impl.hpp,impl/fast_gicp_impl.hpp,impl/lsq_registration_impl.hpp}`，CUDA 对应实现 |
| [VoxelMap](https://github.com/hku-mars/VoxelMap) | `d787ee8ccfb0e509a36adb2c52bd5da97b29c39a` | `include/voxel_map_util.hpp`、`src/voxelMapping.cpp` |
| [GenZ-ICP](https://github.com/cocel-postech/genz-icp) | `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d` | `cpp/genz_icp/core/{VoxelHashMap,Registration,Threshold}.cpp` |
| [FilterReg](https://github.com/bhsphd/FilterReg) | `4638e4c476e2095a588c64470a280bb946a659a7` | `corr_search/gmm/`、`kinematic/rigid/` |
| [LocNDF](https://github.com/PRBonn/LocNDF) | `b44d4f091ffa777679f5271f1f5a724dfb5ed521` | `src/loc_ndf/{models,utils/registration.py}` |
| [PIN-SLAM](https://github.com/PRBonn/PIN_SLAM) | `e2b7fbf328e5fac1d638e217d70a69cbe9f30a52` | `utils/tracker.py`、`model/neural_points.py` |
| [CLID-SLAM](https://github.com/DUTRobot/CLID-SLAM) | `5c4f9e720c716c1f18c3b189c37cc88cacf48e84` | `utils/error_state_iekf.py`、`utils/mapper.py`、`docs/derivation_rotation_jacobian.pdf` |
| [CT-ICP](https://github.com/jedeschaud/ct_icp) | `d467813176c81728f904a5c13a142a67aafebc46` | `include/ct_icp/{cost_functions.h,motion_model.h,ct_icp.h}` |
| [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry) | `fc8d183f18cdcfb9bb4fc754c6d373cedc4cbd04` | `src/dlio/odom.cc`、`include/nano_gicp/` |
| [gtsam_points](https://github.com/koide3/gtsam_points) | `8e94654558dfbe7ddb0341de300daaf17e25ee02` | `factors/impl/integrated_vgicp_factor_impl.hpp`、continuous-time factors、示例 |
| [D-LIO / Fast-TDF](https://github.com/robotics-upo/D-LIO) | `b70df438c6651c69acd276f98850a711ac676570` | `include/dlio/{tdf3d_64.hpp,dlo6dsolver.hpp,grid_64.hpp}` |
| [2Fast-2Lamaa](https://github.com/UTS-RI/2fast2lamaa) | `fbeb70b3d658e955400f36272253ac403cf50652` | `include/lice/map_distance_field.h`、`src/lib/map_distance_field.cpp` |
| [Voxgraph](https://github.com/ethz-asl/voxgraph) | `bd802b5aee54e68e28c94d71cc0fbd7bdda98bd6` | `voxgraph/src/backend/constraint/cost_functions/registration_cost_function.cpp` |

LP-ICP 官方仓库只有说明，作者在 2025-05 明确取消开源，并说明 partially-localizable 方向 soft constraints 可能引入波动。X-ICP 本轮官方项目页未提供可核验完整源码下载；不把第三方同名重实现当原作者实现。Koide 2024 prior-map localization 论文的完整应用与公开 `gtsam_points` 因子库是不同交付物；公开因子库不等于复现了作者完整闭源系统。LP-LIL 2026-11-30 原文可读，本轮在论文/作者来源未找到官方源码，标记**论文可审查、实现未核验**。上述可用性均为本次核验范围，不声称永远不存在其他版本。

## 2. 历史结果真正排除了什么

| 继承证据 | 已确认边界 | 本轮仍有作用空间 |
|---|---|---|
| I10/历史 small_gicp、FAR-GICP 与 covariance 研究 | 特定原始协方差、FROBENIUS、方向约束及运行配置的收益/失败已记录 | VGICP 的点分布聚合、源 covariance 来源、多结构和 soft assignment 并未因这些结果被普遍证伪 |
| CUDA-NDT/OMP、分辨率、邻域与错误 Seed | 后端搜索/目标/optimizer 不等价；更细 target 曾有困难帧收益和正常回退 | 新残差和连续场可改变 objective bias，不能靠复用旧阈值声称公平 |
| E0 Gaussian 球形硬门 | 保守门在实际搜索支持内基本无动作 | 概率责任归一化、outlier mixture、source uncertainty 不是额外硬门 |
| E1 C1 法向方差 ×0.5 | 预选可靠平面大多已薄，59 个干预帧未达原 5 cm 标准 | 不排除多表面、连续距离场、源表达改变；停止普遍把宽 Gaussian 当坏信息 |
| E1-R DIRECT26/27 | DIRECT27 新增 pair 没有正常精度收益且有回退，DIRECT26 不含中心格 | 有限 multi-model 的**选择/归一化**不等于把所有 pair 相加；须独立验证 |
| SIM-8B anchor、历史 R/P/managed fitness | 已有具体 NO-GO 与无触发机会证据 | 本轮不重启；残差级融合是新的信息路径，仍需独立统计模型与时间契约 |

## 3. VGICP：必须区分点分布、体素分布与混合分布

[原论文 III-A/B，式 1–15](https://staff.aist.go.jp/k.koide/assets/pdf/icra2021_02.pdf) 把每个源/目标点表示为局部 Gaussian。其方向 covariance 表示邻域局部表面形状，经谱正则化后通常是 plane-to-plane 度量；它不是传感器已标定独立测量噪声。

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| GICP 式 5：`dᵀ(Ct+R Cs Rᵀ)⁻¹d`；两侧几何同时作用 | `FastGICP::calculate_covariances`；`FastVGICP::update_correspondences` | 当前 NDT 只有 target voxel geometry，source 被压缩成位置；原始 GICP 已有研究，**新问题是 source 几何在当前冻结预处理后是否还可信** |
| VGICP 式 13–15：`μv=Σμj/Nv, Cv=ΣCj/Nv`，每源对体素分布，论文权重 `Nv` | `AdditiveGaussianVoxel::append/finalize` | ADDITIVE **只平均各点协方差**，没有加 `Σ(μj−μv)(μj−μv)ᵀ/Nv`。它不是 NDT 的 voxel scatter，也不是标准 Gaussian mixture moment matching |
| 论文把局部点分布聚合，少点体素仍可定义 | `GaussianVoxelMap::create_voxelmap` | 当前 NDT ≥6 点才有效；VGICP 单个体素可只有 1 点，前提是该点的 kNN covariance 已从更大邻域可靠估计 |
| 一源多目标支持 | `FastVGICP::update_correspondences` 查询 `neighbor_offsets(search_method_)` | 所有存在 voxel 都成为 pair；**不是** posterior responsibilities；扩大邻域可能重复计密集约束，继承 E1-R 警示 |
| 论文式 13 乘 `Nv`；论文 III-C 使用 GN | 当前 CPU `linearize` 第149行乘 `sqrt(num_points)`，`LsqRegistration` 默认 LM | 必须把论文、当前 CPU 与 GPU 实际版本分开；同名 VGICP 不保证完全同目标/权重/步长 |

**S**：本地 `fast_gicp` 默认 `RegularizationMethod::PLANE`，每点谱替换为 `(1,1,1e-3)`；ADDITIVE 为默认聚合，FastVGICP 默认 resolution=1m、DIRECT1。另有 MULTIPLICATIVE：累加 precision 后求逆，均值按 precision 加权；这是 Gaussian product，非多模态 mixture，会收缩 covariance。两者均不能保留同一 voxel 两个独立平面。CPU `compute_error` 在一次 LM 内使用上一次对应与 covariance，而 `linearize` 更新它们，是分层/交替局部模型；没有对随 R 变化的 precision 求完整导数或显式 log-det 项，不能称完全异方差 GMM 最大似然求解。该版本CUDA `compute_derivatives.cu`也乘sqrt Nv，`gaussian_voxelmap.cu::finalize_voxels_kernel`平均点covariance；NDT另走scatter计算，不能混同。

**H：第一项直接参考应为原生 FastVGICP**，先保持 frozen source/ROI/seed，不改后端。明确计入 source tree/covariance、target 预计算/cache、optimization 和 fitness 各部分。固定先验地图允许把 target 点 covariance、voxel aggregation、空间块 halo 离线预计算；source covariance 每帧算。在原始与 frozen 预处理两种设置下比较，避免把更多 source 点的收益误归因目标。GPU 需要报告上传/索引/同步长尾，作者帧率不构成本机 20 Hz 签核。

## 4. Koide 三个实现不能当同一 baseline

| 论文/库功能 | 官方代码 | 本工程适配 |
|---|---|---|
| fast_gicp：PCL 接口的 GICP/VGICP/NDTCuda | `FastVGICP` / `FastVGICPCuda`；CUDA covariance KDTree、bruteforce、RBF 有不同前处理 | 首个参考最快复用本地 PCL；源 covariance 的不同来源必须单列，GPU RBF 不是 KDTree 的无差异加速 |
| [small_gicp](https://github.com/koide3/small_gicp)：Eigen+nanoflann/Sophus，模板 factors/reduction | `GICPFactor`、`GaussianVoxelMap`、`Registration`；JOSS 官方说明含 VGICP | 当前 wrapper `experimental/lidar/src/small_gicp.cpp` 走历史 native GICP，不能因为库支持 VGICP 就说当前已验证了 VGICP |
| gtsam_points：几何 residual 直接作为图因子，支持固定目标/双状态目标、GPU | `IntegratedVGICPFactor_::update_correspondences/evaluate`，`IntegratedMatchingCostFactor` | 本次版本 CPU 只查 transformed point 所在 voxel，未用 fast_gicp 的 sqrt Nv 权重；fixed target pose 可建 scan-to-prior-map factor，支持独立 LiDAR likelihood |

**S**：`gtsam_points` factor 保存原始点/目标分布，在优化器重线性化时更新对应；它不是先求一个带 IMU prior 的位姿、再用 H⁻¹包装成独立测量。不同缓存模式 FULL/COMPACT/NONE 与更新时机影响数值/性能，须固定。现有 PCL LidarMatch 接口没有保留这些几何因子。

## 5. VoxelMap：地图参数不确定性比 Gaussian 形状更具体

[原论文 III-A–D，式 1–7 及 point-to-plane/MAP](https://arxiv.org/html/2109.07082v2) 区分点测量误差、注册位姿误差、平面参数 `(n,q)` 误差。对应方差并非 PCA 最小特征值本身。

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| 球坐标 range/bearing noise → Cartesian covariance；点世界 uncertainty 传播 | `calcBodyCov`、`voxelMapping.cpp` pointWithCov 构造 | 可单独迁移 source range/angular noise；当前 SIM 点真实噪声/逐雷达来源未知时不能照作者参数标定 |
| 平面 `(n,q)=f(p1...pN)`，`Σnq=Σ Ji Σpi Jiᵀ`，保留 n/q 交叉项 | `OctoTree::init_plane` 第132行起，特征向量导数含 `1/[N(λmin−λm)]` | 与 NDT scatter、E1 C1 变薄不同；特征值接近时 normal 参数不稳定，不能把最小轴自动认作可靠 normal |
| 非平面 voxel 继续 octree 分裂，平面保留较大尺度 | `OctoTree::init_octo_tree/cut_octo_tree/UpdateOctoTree` | 可离线固定地图多尺度预建，仅局部读缓存；这是结构分离，超出简单改 λ 的候选 |
| `r=nᵀ(y−q)`，`σr²=[(y−q)ᵀ,−nᵀ]Σnq[...]ᵀ+nᵀΣpoint n` | `build_single_residual` 第624行；范围检查与 sigma gate 后比较一维 Gaussian density，选概率最高 plane | 是**最大密度选择**，非 soft mixture，也非 DIRECT7 全部相加 |
| prior 与 point-plane likelihood 联合 IEKF/MAP | `voxelMapping.cpp` 第886–1004行 `Hsub/R_inv/K` | 原生 association point covariance 和最终 R 计算区分；不能把 query prior P 再独立计入每点噪声 |

**限制**：原论文简化点传播未完整展开位置–姿态交叉项，也未建立同帧各点共享 pose 误差的完整交叉 covariance；本项目不能据“probabilistic”名称忽略这些项。固定地图的 mapping pose covariance 若无原始建图轨迹不能补造，`Σnq`可先作显式模型假设/敏感性，不能声称已标定绝对 map uncertainty。

沿引用扩展的 [VoxelMap++](https://arxiv.org/abs/2308.02799) 以3DoF plane 与合并减少冗余；[C³P-VoxelMap 原文](https://arxiv.org/abs/2406.01195)及[官方实现](https://github.com/deptrum/c3p-voxelmap)用可累计、无点缓存 sufficient statistics 和按需合并，主要补地图内存/更新成本。固定预计算地图场景在线增量优势较小；值得借鉴**可重复合并统计与边界稳定性**，不是现在重写地图的前置条件。[2026推导笔记](https://arxiv.org/abs/2603.15471)是解释性推导而非新算法/独立性能证据。

## 6. GenZ-ICP、LP-ICP、X-ICP：几何度量与局部可定位性

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| [GenZ-ICP III-B/E，式2–3、13–16](https://arxiv.org/html/2411.06766v1)：planarity=λmin/Σλ；`E=αΣ rplane²+(1−α)Σ||rpoint||²`，α为 planar ratio | `VoxelHashMap::GetClosestNeighbor/DeterminePlanarity/GetCorrespondences`；`Registration::BuildLinearSystem/RegisterFrame` | 可靠 normal 用 point-plane，不可靠结构用 point-point；不是普遍强化 normal，与 E1 C1 不同 |
| GenZ correspondence 由有限邻域、normal与最近点共同构造 | 本次代码 min_neighbors=5；27 voxel 所有点估计 PCA，再选最近 target；每轮 α=Nplane/(Nplane+Npoint) | PCA 不是严格固定半径/固定k，地图密度改变 α 和 normal。若全部同类，另类无贡献；P2P 补出的 Hessian rank 不等于真实物理可观测性 |
| [X-ICP V/VI](https://arxiv.org/html/2211.16335v2)：分开 Htt/Hrr 的 eigenvector，分析每 pair normal、`p×n` 在各方向 contribution，none/partial/full 后约束优化 | 官方项目页有流程/论文，未取得完整官方源；需独立实现资格验证 | 论文在 localizability 分类中**省略 Htr**，不是当前完整15D交叉信息模型。局部欠约束可限制无意义更新，但不能修复错误满秩绝对分支 |
| [LP-ICP IV/V](https://arxiv.org/html/2501.02580v2)：point-line + point-plane 的 Jacobian contribution，partial soft、none hard constraints | 官方仓库明确取消开源；不编造函数/行号 | 推广局部贡献定义值得参考，但依赖初值/约束值；作者自己后来指出 partial soft 可能波动，当前不优先重做约束状态机 |

**S**：GenZ 注册器沿用的 GM 权重写成 `kernel²/(kernel+residual²)²`，与 KISS 当前实现同类尺度约定；不能按常规米制 σ 公式逐字移植。**H**：可以作为小型几何混合参考，但必须评价 LiDAR-only GT 改善，不能因为更接近 Seed 或数值H更满秩判优。

后续 [GenZ-LIO 原文](https://arxiv.org/html/2603.16273v1)把 hybrid metric 放入 ESIKF，并增加场景尺度→双分辨率 voxel 与 voxel pruning。2026-12-10 已有[官方公开源码](https://github.com/cocel-postech/genz-lio)，不能沿用早期“将来开源”的状态；本轮核验其可用性和论文架构，未逐函数审完整新仓库，不将其算作已复现算法。自适应 voxel count 的实时价值与本项目高速弯绝对目标是否偏置是两个问题。

## 7. FilterReg 与概率软关联：改变 pair 的语义

[FilterReg CVPR 2019 §3–5，式4–7](https://openaccess.thecvf.com/content_CVPR_2019/papers/Gao_FilterReg_Robust_and_Efficient_Probabilistic_Point-Set_Registration_Using_Gaussian_Filter_CVPR_2019_paper.pdf)使用固定 observation 的 GMM，加均匀 outlier 项，以 EM 估计 model 刚体运动；Gaussian filter 加速 E-step，twist-based LS 加速 M-step。

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| `M0(x)=Σj N(x;yj,Σ)`、`M1(x)=Σj N(...) yj`；软目标 `qbar=M1/M0` | `GMMPermutohedralFixedSigma::UpdateObservation/ComputeTarget` (`corr_search/gmm/gmm_permutohedral_fixedvar_pt2pt.hpp`) | 同一 source 的多个候选被归一化，而非每命中都作为独立有效约束 |
| source confidence=`M0/(M0+c)`；uniform component 给 unmatched 点出口 | `ComputeTarget` 写 `target_i.w=model_weight/(model_weight+outlier_constant_)`，base 默认 c=.2 | 这不是把 fitness 当R；可适用于缺块、source额外结构，但目标方缺失仍可能偏置，密度/尺度必须显式定义 |
| LS rigid/twist M-step | `kinematic/rigid/rigid_point2point_cpu.cpp`、`rigid_point2plane_cpu.cpp` | 原始代码依赖旧 CUDA/OpenCV/CMake，并非零成本 drop-in；有限 voxel mixture 可先数学等价子问题实现 |

原论文的快速 filter 使用共享/对角尺度，**不能直接实现任意每 pair 各向异性 GICP covariance**；加入 `Cs/Ct` 后普通 permutohedral 过滤不再自动保持同复杂度。若改为有限 neighborhood 直接责任计算，应明确这是受 FilterReg 启发的项目候选，非完整 FilterReg 复现。

## 8. 连续地图：先做非神经低成本基线

距离场目标可写 `E(T)=Σi ρ(d(Tui)²/s²)`。右扰动状态 Jacobian 为 `∇d(y)ᵀ[I,0,−R[ui]×,0,0]`。连续函数能消除某些硬 pair 切换，但**不保证无局部极值、无地图偏差或无弱约束**。不同场的定义必须报告。

| 原文/目标 | 官方代码函数 | 本项目最小实现及边界 |
|---|---|---|
| [D-LIO III/IV](https://arxiv.org/html/2505.16726v1)：Fast-TDF，原论文描述 L1 bit-kernel+三线性 interpolation，Cauchy点场距离 | `TDF3D64::computeDistInterpolation`；`DistanceFunction::Evaluate`；`DLL6DCostFunctor` / solver | **最便宜直接源码参考**。本次官方 kernel 实际是 rounded L2 `round(sqrt(x²+y²+z²))`，并含 upper hit bits，必须按SHA报告。无符号截断场；不是 TSDF、不是连续时间轨迹 |
| [Voxgraph](https://arxiv.org/abs/2004.13154)：SDF submap surface-to-field residual | `RegistrationCostFunction::Evaluate`，TSDF/ESDF 八角查询、解析 interpolation Jacobian | 作者系统是 submap pose graph，代码默认4DoF不等于A2RL6DoF；可借鉴 map field 查询与梯度，不能把完整建图性能直接移植 |
| [IMLS-SLAM IV/V](https://arxiv.org/pdf/1802.08633)：`f(y)=Σ wj(y) njᵀ(y−qj)/Σwj(y)`，Gaussian support | 本轮未取得作者 IMLS-SLAM 原始实现；CT-ICP是同作者另一项目，不能冒称等价源码 | 可独立小型实现，但应称 IMLS-inspired：normal 符号一致、混合表面、分母低支持和**权重导数**须处理；不默认法向已可靠 |
| [2Fast-2Lamaa IV-B/D](https://arxiv.org/html/2410.05433v1)：局部 GP field query+gradient，几何 residual 优化 | `Cell::kernelRQ/fit`、`MapDistField::queryDistFieldAndGrad`、`RegistrationCostFunction::Evaluate` | **更有表达力的非神经连续场参考**，固定图可离线解局部 GP。邻域/alpha块选择仍可能引入切换，不能叫全空间严格平滑 |

**S**：D-LIO `DistanceFunction` 在场外返回截断最大距离、零梯度，避免把未知区域奖励成距离0；field内单位显式乘 resolution。三线性场通常 C0，格界导数不保证连续；Euclidean nearest-point distance也在 medial axis 不可微。若简单把map点投到grid，零面受量化偏置，不能声称获得真实 surface 的无偏距离。最小资格验证需要 synthetic plane/corner、格界、signed/unsigned、finite-difference 梯度、flat truncation 等。

2Fast-2Lamaa 本次实现已有 fixed-map localization launch，当前源码可选每点 covariance 投影与 Mahalanobis residual，且注释把地图当 exact；本轮只借鉴 field，不直接引入这些 uncertainty 权重。其查询在没有cell时返回 `(distance=0,gradient=0)`用于排除贡献，因此要另统计有效支持，不能把这些点解释为完美拟合。2024版本实验仅 qualitative；[2026扩展原文](https://journals.sagepub.com/doi/10.1177/02783649261451003)含 no-field 消融与计算审查，证明作者平台存在价值，仍不证明本项目收益。

**H：统一 runner 先做 rigid UDF/TDF baseline**，冻结 source/map/seed，仅换 d 与 optimizer，单列 map precompute 和存储。若从 raw PCD 无法得到自由空间/ray origin，不构造虚假的 signed TSDF；可用 unsigned EDT + interpolation，但标明 point-set field，随后才比较 surface field。不要先训练网络才能回答是否连续目标有价值。

## 9. LocNDF、PIN-SLAM、CLID-SLAM

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| [LocNDF III/IV](https://harmony-eu.org/wp-content/uploads/2023/10/wiesmann2023locndf.pdf)：ray supervision+距离/梯度损失；point-to-field residual，梯度给方向 | `LocNDF` 模型、`utils/registration.py::{register_scan,registration_step,df_icp}` | 固定地图离线训练适合 amortize，但原始 mapped rays/可信 poses 与遍历覆盖是输入要求；只有无序 PCD不能假装复现原生 ray supervision |
| [PIN-SLAM III-A/C](https://arxiv.org/html/2401.09101v2)：稀疏 neural points+局部feature插值+MLP SDF；LM implicit registration | `NeuralPoints::query_feature`、`Tracker::query_source_points/registration_step`、`implicit_reg` | neural-point map支持弹性回环，固定图不需要在线弹性更新；可冻结decoder/map，仅做定位，但需验证原始图训练、洞外梯度与高速度domain |
| [CLID-SLAM 论文官方入口](https://ieeexplore.ieee.org/abstract/document/10884955)：region-specific SDF supervision + IESEKF | `utils/mapper.py` plane/nearest-neighbor labels；`ErrorStateIEKF::h_model/update_iterated`，官方rotation推导补充PDF | 本轮 IEEE 全文接口未成功取得，具体公式以已读源码/官方补充为S，不虚构论文公式号；18D含重力，与当前15D不同 |

**S**：LocNDF `registration_step` 同时除 `distance/gradient` 以局部 gradient norm，再 GN；不是简单把神经输出裸数当真实米制距离。PIN `implicit_reg` 构造 `[p×∇d,∇d]`，GM/有效邻域过滤、LM damping；可选 `cov=H⁻¹×weighted MSE` 为局部近似，不包含map模型/关联错误或全局多模态。CLID `h_model` 使用 `[-∇dᵀR[p]×,∇dᵀ,...]`，`R_inv=w_grad*w_res*1000`，`update_iterated` prior只取一次，反复重线性化SDF；有效点/gradient/std检查是工程条件，不是绝对正确认证。

**H**：连续 field 的表示/梯度与几何级融合可以拆开验证；不需要先复现整个神经SLAM。只有非神经连续场在正常高速弯带来可重复收益，或已确认主要瓶颈是场分辨率/表达容量时，才值得付神经训练与推理成本。不能把神经网络平滑训练偏差当成GT校准。

## 10. 连续时间：CT-ICP 与 DLIO 的作用不是同一件事

| 论文公式/语义 | 官方源码函数 | 当前工程与证据 |
|---|---|---|
| [CT-ICP III，式1–5](https://arxiv.org/pdf/2109.12979)：每scan首尾两pose，`R(α)=slerp(Rb,Re,α), t(α)=(1−α)tb+αte`，point-plane+运动连续性软项 | `CTFunctor<FunctorT>`（`cost_functions.h` 第187行起）、`PreviousFrameFunctor/LocationConsistencyFunctor/ConstantVelocityFunctor` | 有逐点时间可直接把deskew与配准联合；时间已经丢失的fused/source PCD不具备验证输入条件，不能凭点顺序伪造α |
| [DLIO III-D–F](https://arxiv.org/html/2203.03749v4)：IMU粗轨迹+constant jerk/angular acceleration解析点时刻pose，scan-to-map GICP+geometric observer | `OdomNode::deskewPointcloud/integrateImuInternal/getNextPose/propagateGICP`（`src/dlio/odom.cc`） | 通过时间模型修正source几何，可能比NDT目标改动更有价值；其observer不等于当前ESKF，不能抄入而同时融合两次 |

CT-ICP会加入运动软正则；如把当前ESKF prior作为正则，输出便含同一先验，不能再作为独立 LidarMatch。DLIO运动补偿依赖准确初始velocity/bias/IMU时序；其理论observer收敛假设不能覆盖错误地图对应。三雷达原始点时间、每雷达外参、扫描起止与融合同步必须可追溯；69帧 source只支持**冻结deskew后 rigid算法**比较，不支持原生CT算法胜负结论。

## 11. prior-map 紧耦合：LP-LIL 与 Koide 2024

| 论文公式/语义 | 官方实现情况 | 本项目适配 |
|---|---|---|
| [Koide 2024 III-B–D，式2/3/7](https://arxiv.org/html/2402.05540v1)：scan-scan VGICP+scan-map VGICP+IMU preintegration+滑窗marginal，旧状态仍可重线性化 | 完整应用未取得公开官方实现；gtsam_points提供同类 integrated factors，不能说完整复现论文 | 当前 DelayedReplay 是事件重放、单估计器，不是全滑窗联合几何bundle。可先一帧固定prior geometry update验证，再决定是否付跨帧图优化成本 |
| [LP-LIL IV-A，式1–3](https://arxiv.org/html/2611.41363v1)：17D右扰动+重力S²；`min ||x⊟xprior||²P⁻¹ + ΣρH(rj/σj)`，`rj=ujᵀ(Rqj+p)+dj` | 原文可读，未找到官方可核验源码；不编造函数；其landmark-pair是地图重入/全局重定位模块 | 可参考先验地图直接点几何更新；本项目正常高速弯优先，不先抄map-availability状态机与relocalization |

两者的作者实验强调地图缺陷/退化/重入鲁棒性，不能直接推出正常高速弯厘米级绝对X/Y/Yaw收益。LP-LIL论文的地图信息矩阵明确排除惯性prior，值得继承；其门限与S²重力状态不直接移植到当前15D。

## 12. 当前15D融合的三条合法路径

当前实际实现：[`eskf_state.hpp`](/home/ltc/flyagle/eskf_localizer/include/eskf_localizer/kalman_filter/eskf_state.hpp)的误差顺序 `[δp,δv,δθ,δbg,δba]`，p/v在ENU、R从IMU/body到map，`R←R Exp(δθ)`；[`eskf_state.cpp`](/home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_state.cpp) reset 用完整 SO(3) right Jacobian；[`eskf_filter.cpp`](/home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_filter.cpp)保留 Joseph 和 reset。以下是研究接口推导，未改生产方程。

令deskewed base点 `pB`，当前杆臂/外参约定映到IMU点为 `u=pB−lBI`，`y=pI+R u`。继承已经验证的

`Jy=[I,0,−R[u]×,0,0]`。

平面残差 `r=nᵀ(y−q)`，`H=nᵀJy`；距离场残差 `r=d(y)`，`H=∇d(y)ᵀJy`；GICP向量残差 `r=y−μ`，`H=Jy`，白化用独立定义的几何权重。若source坐标已在IMU，直接使用u，不能再减一次杆臂。

| 架构 | 可保留的信息 | 必须的统计/时序契约 |
|---|---|---|
| 位姿级松耦合 | 独立LiDAR-only配准终点、可选可靠方向basis | Seed只初始化/搜索；不在目标中放ESKF prior。输出R需独立标定/模型与相关性处理；局部H逆不自动可信 |
| 信息级压缩 | 在明确线性化点x0汇总 `ΛL=ΣHᵀWH, ηL=ΣHᵀWr`，可rank不足 | 只包含LiDAR likelihood；记录x0、chart、association/map/source版本、robust weights。当前prior在x0时解 `δ=−(P⁻¹+ΛL)⁻¹ηL`；x0≠prior须manifold prior残差和chart Jacobian，不能直接相加 |
| 几何残差级/IESKF | 直接保留point-plane/field/distribution，可随状态更新关联与Jacobian | 每次迭代复用同一个prior，在最终只做一次测量信息注入与P/reset；反复调用普通ESKF update会重复融合同一scan。DelayedReplay必须重算关联或使用明确冻结的线性化记录 |

**共享相关性**：由prior pose引入的点传播满足 `Cov(yi,yj)=Ji P Jjᵀ`，不为 i≠j 自动0。把 `Ji P Jiᵀ`逐点塞进噪声并独立相加会错误处理同一个随机变量；如果再把同prior融合回去，信息重复使用更严重。可以让P只帮助提出有限candidate support，最终LiDAR likelihood仍独立，但这种数据驱动选择也须验证selection bias，不能标为完全独立。

**Hessian不是万能信息**：NDT指数score的精确Newton Hessian可能非正定；GN `JᵀWJ`虽PSD也只描述局部线性化。map bias、对应切换、残差相关、源采样和多模态不自动在其中。信息级接口不能简单传现有NDT Hessian，然后标为可信6D R。若rank不足，使用可观方向basis/低秩factor，避免给不可观方向人为极小方差。

**时间**：69/69同状态Seed/P只证明首消费契约；37帧状态Header晚于scan，不能称scan-time causal prior。迟到观测必须在scan Header一致状态上更新并向后重放；原始geometry和外参/map版本须随事件归档。新的几何重线性化增加replay成本，必须计入最坏回放与100Hz输出长尾。

## 13. 可兼容的最小候选与停止边界

| 优先级 | 可直接实验的最小改变 | 新信息/数学区别 | 本轮/下一步停止条件 |
|---|---|---|---|
| 1 | 原生FastVGICP参考，冻结Source/ROI/Seed | source surface covariance + target点分布聚合；不是旧NDT λ修改 | 若正常独立窗口无可辨识收益，归档具体实现/预处理，不推广为所有VGICP失败 |
| 1（独立） | 非神经 rigid UDF/TDF map query+解析/验证梯度 | 连续目标、离线map场；不新增prior，不训练网络 | grid bias/flat区造成正常回退或仅靠更多点有收益则停止该设置；不靠分辨率扫描制造通过 |
| 2 | 有限多Gaussian责任归一化+uniform outlier | `πij ∝ aj N(rij;0,Σij)`，每源总inlier责任≤1，避免pair密度直接增加信息 | 用同一Gaussian/邻域先与原生VGICP独立对照；错误结构责任集中、实际GT无收益即停止 |
| 2 | raw-map多结构局部cell，最多少量稳定components | 不把双平面平均成单协方差；离线预计算减在线成本 | 必须先有混合结构引起系统性residual/pose bias证据；只改善fitness不晋级 |
| 3 | 独立LiDAR信息factor→15D prior一次更新 | 保留方向与耦合，避免位姿压缩 | 先独立前端GT收益+状态/P时间契约；无独立geometry收益不能以更靠近prior冒充 |
| 条件性 | CT-ICP/DLIO、神经field | 逐点时间/运动模型、或更高表达容量 | 原始三雷达时间缺失仅阻断CT验证；非神经场无作用空间不强行训练网络 |

概率候选的一个完整定义（**H，不宣称学术新颖性**）为：

`L(T)=−Σi log[ ε/V + (1−ε) Σj∈Ni aj (2π)^(−3/2)|Σij(T)|^(−1/2) exp(−rijᵀΣij⁻¹rij/2) ]`，`Σij=Cmap,j+R Csource,i Rᵀ+Σmeasurement`。

`aj`是事先定义的component prior，不能用GT调；每source responsibility含outlier分量。若EM M-step固定Σ与responsibility，只是交替近似，记录真实L和姿态步；若优化全L需包含Σ随R的导数/logdet。局部surface shape若人为PLANE正则，其概率密度不代表物理噪声，故仍是明确的surrogate，不因写出Gaussian就声称统计已标定。先实现单层有限mixture，随后才考虑multiscale/GPU；不要同轮加入source改采样、地图重建和ESKF prior。

所有候选须保留69帧现有阈值/重复性、T8连续窗口冻结mask与另一独立弯/直道；GT不进入关联/核/ROI选择；缺块、target缺失和额外结构分开。小样本逐帧配对、分窗报告，不用相邻帧伪独立P95。当前GT参考点与共同纵向偏差边界继续适用，不事后拟合。

## 14. 与本轮 NM1 实测收口，下一项选择

本轮已有的 [NM1 连续多平面场实测与融合设计](13_NEW_METHOD_FUSION_DESIGN.md) 是必须继承的新证据，不能把本文第13节的宽泛概率/field名称当成“全部尚未试过”。NM1 已含：原 ROI 的1.5m局部PCA平面、置信选择、3m紧支撑空间核、逐source归一化、固定outlier底座、BFGS/Armijo。其 `q=ε+(1−ε)Σwa/(κ+Σw)` 是明确的**归一化多平面伪似然场**。本文有限GMM建议不能只换名重跑该组合。

NM1 69帧已实际align：5cm横向改善12、恶化1，其中10个改善集中同一85.8s窗；另有Yaw≥.03°恶化7、纵向≥5cm恶化16（受共同参考偏差边界限制）。优化 P50/P95/max=69.30/102.28/116.25ms，未含地图场构建。它已足以停止该具体结构/尺度/求解器组合进入连续GT与闭环；没有理由再扫描σ/h/κ挽救它。它也没有测试源点covariance、原生VGICP、经典栅格距离场、神经field或逐点时间联合优化。

**实验组合与顺序明确为：**

1. **现在：原生 FastVGICP CPU baseline**，先与A0相同source/ROI/seed，输出官方原生covariance/voxel语义，再按同点数预算报告native preprocessing。其目标/聚合/optimizer差异已在第3节锁定，不先叠加新的soft模型。
2. **下一项独立参考优先 TDF/UDF，而不是再次泛化的soft-plane场。** 从冻结raw/ROI地图预计算 classical distance lattice，三线性query+验证梯度，用相同source/seed真实align。它改变为**最近表面距离/点集距离**，与NM1“宽空间核内多个plane的平均解释”直接不同，并可离线cache、每点常数查询；因此对objective bias和成本的区分更清楚。须明确raw-map与downsampled-map两个身份，先synthetic plane/corner验证场零面偏置，不把粗occupied-grid点距叫无偏真实surface距。
3. **概率soft assignment随后有条件进入**：原生VGICP若已有正常GT作用空间，或实测证明有意义的不同结构候选被无归一化重复计入，才用**同一VGICP source/target covariance与同一有限candidate集合**，单改responsibility/outlier likelihood做消融。NM1无source covariance、使用PCA平面surrogate与空间支持归一化，不能当作该受控full-Gaussian消融；反过来也不能在没有新证据时以“概率”名义重复NM1。

这个优先序是按可归因性与实现成本作出的**H研究判断**，不是预言TDF会胜出。如果TDF在正常GT无可辨识改善，按具体grid/field定义归档；若VGICP/TDF均无收益，则应提高source运动补偿/GT-map契约与融合信息路径的优先级，不继续堆邻域/权重。

## 15. 本次审查结论

现有负结果支持停止“更多相邻Gaussian全部相加”和“普遍变薄”，没有排除**源分布信息、责任归一化的多结构模型、连续地图残差、几何信息直接融合**。原生VGICP与非神经field都已有清楚数学目标、可读源码、冻结数据输入条件，可直接小规模align；不必等待新的长期shadow阶段。当前最难的不是选择新方法名称，而是分开source/target几何、关联语义、objective bias与prior信息，并把实际GT收益归因到单个改变。

本文源码资格是只读公式—实现审查；未编造任一方法已在A2RL通过20Hz/100Hz、实车绝对GT或ESKF闭环验收。CLID论文全文、X-ICP完整官方实现和LP-LIL官方源码仍属明确证据缺口；它们不阻塞已具备输入与实现的独立候选。
