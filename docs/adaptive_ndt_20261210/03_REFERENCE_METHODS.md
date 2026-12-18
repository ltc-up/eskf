# KISS-ICP、FAR-LIO、LIO-EKF、MAD-ICP 原理与源码审查

以下明确区分 **[P]论文、[S]源码、[E]作者/项目实验、[H]面向本系统假设**。官方源码固定commit见 [版本manifest](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/baseline_manifest.json>)；KISS/LIO/MAD下载到外置卷，FAR使用本地干净版本 `ef20510316ad1f8dbf2e428e4a193f700493eccd`，不更新已有仓库。论文PDF及公式页渲染保存在同目录 references。MAD下载版本包含补充材料VI–VIII/算法；LIO-EKF官方仓库及论文所列资源中未取得独立补充文档，不据此编造附加设计。

## 1. KISS-ICP

### 1.1 方法关系与公式定位

[P] 原论文 [Vizzo et al., RA-L 2023](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/vizzo2023ral.pdf)，III-A运动预测/去畸变、III-B采样、III-C地图、III-D自适应距离（式5–10）、III-E求解（式11–15）。其核心是恒速模型预测，运动补偿后两级采样，frame-to-local-map点到点ICP，历史模型偏差为关联距离与鲁棒估计提供尺度。作者实验证明整套设计在其数据集具备泛化性，不是固定先验地图绝对定位可靠性证明。

[S] [KISS RegisterFrame](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/pipeline/KissICP.cpp:35>) 的变换顺序：

```
T_seed,k = T_last · ΔT_last
T_match,k = Align(source, map, T_seed,k, max_distance=3σk, kernel=σk)
Dk = T_seed,k⁻¹ T_match,k
更新尺度；map.Update(frame_downsample,T_match)；ΔT_last=T_last⁻¹ T_match
```

源码中的历史偏差标量为

`δk = ||trans(Dk)|| + 2 r_max sin(angle(rot(Dk))/2)`。

它是半径≤r_max点被偏差变换移动的三角不等式上界；是**预测模型所需纠正量**，不是最终残差、位姿真值误差、车辆每帧行驶距离或Gaussian sigma的直接测量。

[KISS AdaptiveThreshold](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Threshold.cpp:30>) 构造 `SSE=initial_threshold², n=1`；若 `δk>min_motion_threshold` 才 `SSE+=δk²,n++`，返回 `σ=sqrt(SSE/n)`。当前pipeline默认 initial=2m、min=.1m、range100m；初次关联范围实际为6m，不能把变量名initial_threshold等同论文表格的τ0。这个统计没有减均值，严格是有先验伪样本的RMS；不是任意误差分布的无偏标准差。

### 1.2 初始化、遗忘与污染

[S] 当前统计没有窗口、EWMA、离群裁剪、异常冻结、置信度标签或自动上限。低偏差不计入，防止长静止/匀速把尺度压到0；它也使曾经大偏差在后续低偏差时期不被稀释。只在pipeline Reset重建统计。异常大偏差可能长期放宽阈值，错误Seed与错误Match共同偏移又可能产生很小δ，因而错误历史不一定表现为“尺度变大”。

[S] `UpdateModelDeviation`在配准返回后直接执行，没有用外部GT、NIS或匹配成功valid门。地图为空则registration返回Seed，δ≈0，不新增有效误差样本。论文“成功ICP历史”的语义不能被解释为代码已实现独立可信性检查。

### 1.3 关联、核、优化与采样

[S] [KISS VoxelHashMap::GetClosestNeighbor](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/VoxelHashMap.cpp:46>) 搜索当前hash voxel与周围26格原始保留点，再按3σ过滤。**放宽3σ不会扩展这27格的物理搜索支持**。每voxel最多20点并以最小间距维护；local map随pose更新、删除过远voxel，非固定先验地图。

[S] [KISS BuildLinearSystem](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Registration.cpp:80>) 构建点到点三维残差，左扰动J=`[I,-[p_map]×]`，加权JᵀJ/Jᵀr，LDLT解一次6维GN，再左乘变换，直到dx范数小或max迭代。源码有默认500次上限；论文III-E描述不设最大迭代，不能混用。

特别注意当前实现权重：

`w = kernel_scale² / (kernel_scale + ||r||²)²`，pipeline传 `kernel_scale=σ`。

这是当前代码的数值表达式；若把σ当米，则式中相加量的单位需重定义，不能直接转写为常规 `σ⁴/(σ²+r²)²` 声称逐字等价。论文式13及历史实现含 `/3`，当前版本已经改变调用尺度。移植时应显式定义 squared scale `κ [m²]` 或 std `s[m]`，并验证权重曲线，不能以相同Geman-McClure名称忽略参数约定。这里指出实现约定差别，不在本轮修官方代码。

[S] [KISS Preprocessor::Preprocess](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/kiss-icp/cpp/kiss_icp/core/Preprocessing.cpp:40>) 去畸变按归一化逐点时间u用 `Exp((u−1)Log ΔT_last)p` 对齐扫描末端，range裁剪；双采样先.5v用于地图，再1.5v用于求解，保留原点而非质心。零时间跨度、时间字段缺失等需单独契约验证；本项目已有三云deskew，不能二次套用KISS deskew。

[H] 高速加减速时δ增大会允许大一些的正确关联；它无法修正传感器时间错位、地图不存在对应面、遥远错误分支，也不保证较大关联门保留的是正确几何。长时错误反馈中，尺度可能污染或无变化，两者均不能作全局分支信号。

## 2. FAR-LIO

### 2.1 论文与完整定位链

[P] [Leitenstern et al., FAR-LIO](https://arxiv.org/abs/2606.26010)，III-A扫描pipeline与III-B sensor fusion；III-A2式1–6为点covariance、GICP/Cauchy，式7为LiDAR位姿差速度，III-B式8–11为9D运动学EKF/延迟观测。它面向高速赛车并在作者最高250km/h设置评估，提出CUDA voxel hashmap、稀疏感知GICP和自适应子图密度；作者整系统成绩不能证明本系统单个模块收益。

[S] `tam_odometry::cloud_callback`：转换输入/查TF得到scan-time external guess→pipeline preprocessing/可选polynomial undistort→registration frame采样与source covariance→map kNN→GN/LM→diagnostic/tangent→threshold历史更新→可选map更新→pose/twist/covariance发布。`EXTERNALGUESS`来自估计器TF；查不到指定Header会尝试latest，再回退历史猜测，故需额外审计时效。map handler提供CPU与CUDA版本，支持固定PCD加载且update_map=false；默认演示配置online update与本项目固定地图运行配置不同。

[S] [FAR CUDA_GICP_EXT 编译期类型](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/base/odometry_types/include/odometry_types/odometry_config.hpp:198>) 编译期选择CUDA GICP、Cauchy、adaptive threshold、constant pose covariance。map 4m voxel、每voxel容量40、kNN10；在27邻格有限支持内检索。FROBENIUS点协方差为 `C0=C_sample+1e-3 I; C_far=||(C0)⁻¹||_F C0`；SVD策略则替换谱，二者不是同一个统计噪声模型。邻域不足退为点到点式约束是稀疏感知策略；退化/法向可靠性和绝对分支仍不是同一问题。

### 2.2 自适应机制如何继承、修改KISS

[S] [FAR AdaptiveThreshold::set_model_deviation](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/threshold_handler/include/threshold_handler/adaptive_threshold.hpp:55>) 同样计算 `D=T_guess⁻¹T_registered`、δ为平移范数+最大量程旋转弦长。首调用只存previous_init_guess/initialized；之后同时要求“初值平移超过3×min”和“δ>min”才累计SSE。get_threshold返回 `min(sqrt(SSE/n),10m)`，默认运行min=.25m、initial1m、max_correspondence_range100m。

**本版本 `previous_init_guess_`仅在首调用赋值，后续没有刷新**。因此源码中的运动条件相对首次guess，不是相邻帧平移>0.75m。它也没有滑动窗口或自动遗忘；输出10m上限不限制内部SSE污染。`init()`只设SSE，不能未经核对就当作完整历史重置函数。

[S] [FAR pipeline 阈值调用链](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/odometry_pipeline/include/odometry_pipeline/odometry_pipeline_impl.hpp:181>) 从handler取σ后，给registration **关联门3σ、kernel σ/3**。当前KISS pipeline则传kernel σ；即便δ/RMS形式相同，配准影响也不同。阈值handler接口只依赖两位姿，原则上可与ICP/GICP解耦，但**接入NDT仍需定义距离作用对象**。

[S] 诊断后即调用threshold更新；此调用不以diag有效/solver收敛为条件。map.update配置打开时同样没有按注释“成功才插图”执行显式状态门；固定地图update_map=false可避免地图被错误帧在线写入，**不能避免阈值污染**。

### 2.3 核、优化、covariance与融合

[S] [FAR robust_kernel_weight](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/robust_kernel/include/robust_kernel/robust_kernel.hpp:31>) Cauchy按欧氏残差 `w=1/[1+||r/s||²]`，权重乘入GICP信息矩阵；Huber分支直接比较r²和kernel_scale、GM约定又不同，不能用一个“米尺度”解释所有核。GICP精度来自source/target局部协方差，目标为各向异性残差；source/target正则与核共同决定方向权重。

[S] [FAR Gauss-Newton 求解](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/registration_handler/include/registration_handler/registration_handler_base.hpp:282>) GN/LM每轮重新关联，dx求解、SE3更新，支持迭代/时间限制及step收敛。收敛状态只表示求解停止契约。源码中没有把“局部H满秩”变成绝对正确认证的完整闭环。

[S] [FAR ConstantCovariance](</home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/odometry_cpp/modules/covariance_handler/include/covariance_handler/constant_covariance.hpp:52>) `ConstantCovariance`从零矩阵经配置min_cov填输出，不依赖本帧correspondences；这与点协方差、registration Hessian完全不同。原生EKF的measurement covariance adaptation、source timeout/outlier处理是在另一层，不能宣称FAR用已标定GICP H⁻¹提供本项目6D R。

[S/E] 原生 `StateEstimation3DEKFKin` 是9D `[map p,Euler,body v]`，IMU做输入，偏置处理不等于本项目15D联合bg/ba；测量锁存/上采样与delay compensation在融合侧。SIM-2实跑还启用参考RP且WARN no-valid-ssa，不能当成“只换了NDT”或tight point-residual ESKF。重复观测处理、残差截断、R缩放不宜直接移植。

### 2.4 当前项目实际覆盖了什么

| 证据 | 真正包含的机制 | 不能推出 |
|---|---|---|
| AK/I7/G2工程审查 | source channel、延迟、valid、地图双缓冲等设计 | adaptive threshold已改善A2RL |
| 历史FROBENIUS单项 | 正则公式受控移植，结果负增量 | 原生FAR整体不好 |
| I10 G2 `Far::align`（[I10 FAR-GICP 独立适配器](</home/ltc/flyagle/eskf_localizer/experimental/lidar/src/far_gicp.cu:29>)） | 单独CUDA registration，固定`correspondence_distance_m`与`far_kernel_scale_m`；点cov SVD | ThresholdHandler已经测试 |
| Phase BG native实车 | 连续4216个cloud Header与4209个返回，0/75/150ms工程参考/超时尾部已统计 | 完整系统确实试过，不是adaptive开关消融，也不是绝对GT |
| SIM-2 native FAR full1 | 原生adaptive pipeline+固定PCD+原生9D EKF+参考RP，map cov FROBENIUS，内部undistort关 | adaptive单项因果收益；其姿态优势可直接转移ESKF |

[H] 对本项目优先借鉴“统计尺度→关联/鲁棒化”的解耦思想；不复制10m上限/.25m门、不复制初始guess运动门实现、不复制失败帧历史更新与重复融合。

## 3. LIO-EKF

### 3.1 状态、运动与紧耦合观测

[P] [Wu et al., ICRA 2024](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/wu2024icra.pdf)，III-A式1–6状态与误差传播；III-B式7–15点到点观测/信息形式更新；III-C式16–18预测、地图离散和range噪声构成关联阈值。方法使用较好的INS预测，使单次EKF线性化即可给出有效更新；“简单”依赖预测和关联质量，不表示任意错误Seed也无需迭代。

[S] 状态为15D误差 `[δp,δv,δφ,δbg,δba]`，map/global Phi-angle姿态误差；`imuPropagation.cpp::insMechanization`处理角/速度增量及coning/sculling项；[LIO-EKF::statePropagation](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:224>)传播Phi、Q。初始化配置提供初始pose/速度/bias及std，重力常数源码为9.782940329221166。它并非当前右乘body-error模型的逐项等价版本。

[S] IMU推进时按LiDAR时间与相邻IMU的关系选择先更、后更或拆分IMU；`processScan`以预测运动deskew，双voxel采样，变换到IMU frame。KISS v0.2.10提供voxel map；不是当前下载KISS main的接口/参数都相同。其地图是在线构建，固定先验地图需要另适配。

### 3.2 自适应阈值：论文与代码差别

[P] 预测误差映到点空间的标量上界为

`d(R,t)=2 rmax sin(Θ(R)/2)+||t||` （式16）。

以相对运动协方差经unscented transform得到σ²p2p，地图项σ²map=v²/m（式17），range项σ²range；假设独立，论文式18为 `τ=3 sqrt(σ²p2p+σ²map+σ²range)`。这三个量的意义是**关联距离容忍度**，不是输出位姿误差置信区间。

[S] [LIO-EKF::ekfPredict](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:433>) 同时维护posterior `Cov_` 和 `Imu_Prediction_Covariance_`；后者在LiDAR更新后置零，按Phi/Q在IMU间传播，表示自上次LiDAR以来累积过程误差（另加小数值floor），并非完整posterior pose P。

[S] [LIO-EKF::lidarUpdate](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:302>) 保留pose6×6的p/att及交叉项，map uncertainty实际=`voxel_size²/max_points_per_voxel`（容量参数，不是每voxel实测密度）、range实际固定`.05²`，**代码系数为6而不是论文3**。定义过的SIGMA_POINT/POINT_NOISE_COV未被该更新路径采用；不把未用变量当实际观测模型。

[S] [LIO-EKF sigma-point 尺度传播](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/unscendent_transform.hpp:80>) 用13个 `Exp(±L_col)·mean` sigma poses（L为协方差Cholesky），变换d时**量程硬编码100m**；均值乘1/13，variance为`.5 Σ(d_i−mean)²`，并非直接套库默认UT权重。代码mean relative_pose取 `bodystate_pre⁻¹bodystate_cur`，而pre在每IMU末刷新；它与“相邻LiDAR相对运动”文字不自动等价，需要时间分支进一步核对，不能不经推导复制。上述差别足以排除逐字移植阈值参数。

### 3.3 更新的实际数学

[S] 在prior处找点到点对应，r=`p_world−q_map`，H位置I、姿态`[p_world−t]×`（符合其误差注入符号）。点权重源码固定`R_inv=1000I`，不是每点Σpred+Σrange的完整异方差白化。累积 `A=ΣHᵀR⁻¹H, b=ΣHᵀR⁻¹r`，解 `δ=(A+P⁻¹)⁻¹b`、`KH=(A+P⁻¹)⁻¹A`，一次更新P再反馈p/v/R/bg/ba（[LIO-EKF::stateFeedback](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/LIO-EKF/src/lio_ekf.cpp:473>)）。避免构建3N×3N矩阵是实时性来源之一。

[S] 源码有`max_iteration`循环，随附四份config均为1；不能说源码绝不支持多次。实际used路径Cov更新=`Cov−KH Cov`，而另一个通用ekfUpdate函数有Joseph形式；不能把后者冒称LiDAR实际路径。当前系统保留Joseph，无需跟随更改。

### 3.4 向松耦合ESKF迁移的边界

[H] 可以迁移过程误差尺度/点级传播，前提是保存首轮配准前的因果预测。当前固定地图是绝对map frame，LIO-EKF相对过程协方差只描述短时增量，不能完整表达已经发生的全局偏差。若需相对位姿P，应保存跨时刻相关性，或显式维护独立于地图观测更新的过程累积误差；简单相减两个P不成立。

[H] 对本系统右扰动 `y=p_i+R(q_base−l_bi)`，可用

`J_y=[I, -R[q_base−l_bi]×]`，`Σ_y=J_y P_pose J_yᵀ`。

必须保留 `P_pθ` 交叉项，外参杆臂与body/map chart一致；二维trace(P)会丢失方向与距离依赖。LiDAR极坐标噪声另经测量雅可比、地图模型误差另定义，不把Gaussian shape协方差当成map mean不确定性。

若仅用Σ_y提出关联搜索候选，最终保留独立点云似然和固定R，相关性风险较可控但selection bias仍要测。如果优化中再加ESKF prior或预测precision，输出已含同一prior；当作独立LidarMatch再Joseph融合会重复计信息。需要紧耦合或显式交叉相关处理，超出低成本候选。

## 4. MAD-ICP

### 4.1 论文及补充材料

[P] [Ferrari et al., RA-L 2024](https://arxiv.org/abs/2405.05828)，III-A PCA kd-tree、III-B式2–4关联/残差、III-C局部图、III-D式5–6速度；补充VI算法1–4、VII实时讨论。论文用结构树同时做降维、法向与查找，使用局部不确定性选keyframe；没有证明逆Hessian是固定地图绝对定位的已标定协方差。

### 4.2 几何表示与数据选择的真实落点

[S] [MADtree::build](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/tools/mad_tree.cpp:47>) 对节点点集计算μ/C与特征向量；沿最大主轴分裂。最大包围盒尺度低于b_max停止；薄方向bbox低于b_min时保存plane_predecessor，让更小叶子继承较大尺度稳定normal。少于3点时从祖先借normal。叶子用最近实际点替换代表均值，减少质心离表面的问题。

[S] [MADtree::bestMatchingLeafFast](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/tools/mad_tree.cpp:144>) **沿PCA分裂面单路径下降，不回溯**，并非通用kd-tree精确Euclidean nearest neighbour。[MADicp::update](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/mad_icp.cpp:74>) 再做球范围检查 `r=b_max+b_ratio||p_source||`，以量程增加容忍半径；这不是KISS基于运动历史的阈值。

[S] [MADicp::errorAndJacobian](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/mad_icp.cpp:59>) 使用target normal做点到面残差 `e=n_fᵀ(Rp_m+t−p_f)`；右扰动J=`[nᵀR, -nᵀR[p_m]×]`。[MADicp::update](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/mad_icp.cpp:74>) Huber的内部阈为构造时`sqrt(rho_ker)`，再乘 **target面厚度权重 `(1−bbox_f(0)/min_ball)²`**。它保留更可信薄面的贡献；不是按H特征向量挑一个“最优点子集”，也没有全局重复结构检测器。应验证bbox范围、薄面假设与动态物体，不据权重高直接信任绝对位姿。

### 4.3 优化、uncertainty与地图

[S] `MADicp::updateState`累积H/b，LDLT解δ，右乘增量。[MAD Pipeline::compute](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/references/mad-icp/mad_icp/src/odometry/pipeline.cpp:125>) 并行对多个keyframe树关联，同一source可对不同树贡献；有max迭代和real-time剩余预算。`matched_`最后轮会清空重算，但提前anytime退出时可能保留此前轮匹配union，故support ratio的时刻语义不能默认与最终位姿一致。

[S] `current_frame->weight=det(H⁻¹)`，当匹配叶比例低于p_th时，从候选队列取最小weight的帧入forest，限制keyframe数量。信息量决定**选择哪张图**，支持比例决定**何时换图**。这不是在线标定的6D R，也没有显式处理全局多模态、残差相关、固定地图误差、鲁棒权重估计或chart单位归一化。

[S] 速度用最近pose窗口拟合，预测下一pose；deskew按方位排序分块和标称sensor_hz，依赖扫描模式，不能直接应用于三个不同安装方位/扫描起点的已融合云。

[H] 固定先验图可离线预计算PCA层级、normal、厚度、支持点数、稳定性和索引，避免每帧在线建图；静态tree缓存只按空间块切换。需防止tile边界使normal/支持突变，以邻域halo预计算。当前NDT已有Gaussian几何，先用实际raw成员审查normal可靠度和目标梯度集中度，优于立即移植整套MAD。

## 5. 方法的开放比较

| 维度 | 当前OMP | KISS | FAR native | LIO-EKF | MAD |
|---|---|---|---|---|---|
| 地图 | 固定PCD局部ROI Gaussian + raw NN树 | bounded voxel points在线图 | voxel point cov、CPU/CUDA、在线或PCD | KISS voxel在线图 | PCA树forest keyframes |
| 残差 | point-to-distribution多Gaussian指数score | point-to-point | GICP各向异性+稀疏P2P | point-to-point进EKF | point-to-plane |
| 自适应 | 当前无KISS统计 | model deviation RMS | RMS+运动条件/输出cap | process covariance→distance | 量程半径+面结构/信息选图 |
| prior作用 | Seed/ROI；解完后独立pose更新 | 恒速Seed/deskew | external EKF Seed/deskew | 同一滤波器传播+点观测 | 平滑速度Seed/deskew |
| 方向信息 | Gaussian与H存在但wrapper压缩 | 点到点空间结构隐含于JᵀJ | per-point precision | HᵀR⁻¹H与P联合 | target normal与厚度 |
| 退化能力 | 局部量可诊断，非分支分类 | 无全局可信门 | 状态诊断不证明全局 | prior帮助弱方向，错误先验仍风险 | H局部不确定，错误满秩仍可 |
| pose R | legacy F proxy；ESKF固定R | 无已标定pose R | 当前类型constant floor | posterior state P，不是独立pose R | inverse H近似，未标定 |
| 错Seed退出 | 有限盆地 | 3σ门可能太紧/被污染 | 同类风险、kernel/稀疏支持耦合 | 强依赖短时IMU先验 | 受树匹配和P2Plane盆地影响 |
| 实时成本 | OMP+ROI建图/NN fitness长尾 | 无normal较轻，27格有限 | GPU构图/拷贝/同步 | 一次15D求解，无大矩阵 | PCA建树+forest并行/anytime |
| 适配优先 | 保持基线 | 尺度思想，需NDT数学定义 | 工程/关联分层，拒绝旧负公式 | 因果点空间不确定性 | 离线结构/面厚度旁证 |

不扩展成SLAM综述：本轮未新增FAST-LIO2/iG-LIO/PIN-SLAM移植任务。当前直接缺口已是NDT实际关联贡献、GT固定输入与先验相关性，更多完整系统名称不能补齐这些证据。
