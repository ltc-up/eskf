# NM1：连续多平面地图场与 15D ESKF 融合契约（2026-12-10）

## 本轮结论的边界

本页承接 [09 同帧 GT/预测 P](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md) 与 [10 E1-R 关联/传递](10_E1R_ASSOCIATION_AND_TRANSFER.md)，不重开历史 GICP/CUDA 的分辨率、FROBENIUS/SPECTRUM、错误 Seed 盆地、LM 或直接扩大 DIRECT7 的负结果。当前正常高速弯的实际 scan-Header LiDAR prior 往往优于 NDT Match；低 NDT fitness、低 NIS 和满秩不能说明绝对地图姿态正确。C1 选择性变薄与 DIRECT27 的既定实现分别 NO-GO。固定输入 69 帧只是七个短窗的机制筛选，不是独立场景数量为 69 的验收。

本轮新增一项**研究独立、无 GT 进入优化**的连续多平面地图场实际 align，称为 **NM1**。源码文件因实验创建顺序名为 [e2_surfel_field.cpp](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e2_surfel_field.cpp>)，结果保存在沿用的外置 `phase_adaptive_ndt_e2_2026-12-10` 目录下的 [69 帧 CSV](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/e2_surfel_field.csv>)；[运行 manifest](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/nm1_manifest.json>) 固定源码/二进制/输入/输出哈希和常数。这里的目录名不代表既定分阶段实验中的 E2 固定观测融合已经执行。NM1 以同一冻结 source/ROI/精确 Seed 为输入，不改变生产仓库、默认配置、ESKF R/P 或 DelayedReplay。**本实现 NO-GO 晋级**：一窗有真实配对收益，但跨窗不稳且优化耗时超过 50 ms 帧周期；连续地图场方向本身未被这个单一实现穷尽。

## 为什么尝试新的配准目标

E1-R 证明 DIRECT27 的新增 pair 有实质指数权重，却未改善正常高速弯，且其优化目标在 GT 姿态并不比 NDT Match 高。这提示问题不仅是“少搜几个 voxel”；当前 Gaussian 均值/协方差、source 压缩、地图与 GT 契约也可能共同决定偏差。历史 GICP 点协方差和错误 Seed 退出只有特定单帧/代理结论，FAR 固定阈值适配器也没有证明自适应迁移收益。这里保持相同冻结输入与地图，换成平面**距离场目标**检验是否有可辨识的几何增量；不是 NDT leaf、DIRECT 或 R 的参数扫描。

旧 GICP 把单个或少量点对应的协方差放入 Mahalanobis 目标；FastVGICP 对多个 voxel pair 求和且目标聚合无本方法的逐源点责任归一化。D-LIO 的连续 TDF 是插值后的欧氏距离场并用 Cauchy/SE(3) 求解。本候选用地图局部 PCA 平面、紧支撑空间核、逐源点归一化和均匀 outlier 底座构造**多结构伪似然**。这些方法的目标函数、地图预处理和时间预算不同，不能以裸 score、fitness 或 Hessian 数值横比。

## 地图场、残差与优化

对冻结 ROI 地图按现有 1.5 m 网格分组，六点以下舍弃。每格计算点均值 `μ_j` 与样本协方差特征值 `λ0≤λ1≤λ2`；最小特征向量 `n_j` 是局部平面法向。几何权重

`c_j = clip(1−max(0,λ0)/λ1,0,1) · clip((λ1/λ2)/0.15,0,1)`，`c_j<0.2` 舍弃。

这抑制线状与显著混合格，但并不声称留下的平面绝对正确。若 source 点 `u_i` 由 base pose `T=(R,t)` 变为 `y_i=t+R u_i`，定义 `d_ij=n_jᵀ(y_i−μ_j)`。法向正负不影响下面的平方项。令 `h=3 m`，`σ=0.3 m`，

`w_ij=c_j [max(0,1−||y_i−μ_j||²/h²)]²`, `a_ij=exp(−d_ij²/(2σ²))`, `W_i=Σ_j w_ij`, `B_i=Σ_j w_ij a_ij`。

一个 source 点的目标是

`q_i=ε+(1−ε) B_i/(κ+W_i)`, `E_i=−log q_i`, `E(T)=mean_i E_i`,

其中 `κ=.25`、`ε=.05`。这两个常数只固定稀疏支持的伪计数和场外代价，未用 GT 拟合，**不是已标定的概率或 LiDAR 量测方差**。局部平面项在每个 source 内按 `κ+W` 归一化，减少地图格数本身造成的得分偏向；空间核在半径边界函数和一阶导数都到零，因此一个候选进入/离开支持时目标连续。场外 `E_i=−log ε` 且梯度为零；若多数点完全失配，此方法没有自行找回正确分支的能力。

为核对实现，令 `D=κ+W`、`q=ε+(1−ε)B/D`，则

`∇_y E_i=−(1−ε)/q · [∇B/D−B∇W/D²]`,

`∇W=Σ ∇w`, `∇B=Σ(a∇w+w∇a)`, `∇a=−a d n/σ²`。

代码在固定 Seed chart 上用解析 6D 梯度、BFGS 与 Armijo 线搜索；位置单步不超过 .3 m、右姿态单步不超过 .03 rad，最多 25 次，目标没有 Seed/P 的二次惩罚。该步长只是数值求解边界，不能把“离 Seed 近”解释为观测可信。场构建/PCD 读取与 `align_ms` 分列，后者仅优化；不能直接代替 20 Hz 回调、地图更新、ESKF 后缀重放的端到端预算。

## 15D 右扰动下的点残差

现有状态误差次序为 `[δp_map,δv_map,δθ_right_body,δbg,δba]`，名义姿态注入 `R←R Exp(δθ)`；代码以 `p_base=p_IMU−R l` 表示 IMU 到 base 的固定杆臂 `l`。若 source 是 base 点 `q`，置 `u=q−l`，则 map 点预测 `y=p_IMU+R u`，一阶雅可比

`J_y=[I₃, 0₃, −R[u]×, 0₃, 0₃]`。

地图平面残差按观测减预测定义为 `r_j=n_jᵀ(μ_j−y)`，因此量测函数的 1×15 雅可比 `H_j=n_jᵀ J_y`。若沿用负对数伪似然，梯度应经同一个 `J_yᵀ` 回传；不能把平面法向、NDT `C_j` 或地图形状厚度误称为独立点噪声。若用预测协方差仅帮助搜索，`Σ_y=J_y P_prior J_yᵀ` 必须保留位置–姿态交叉项；点测距、地图均值误差应分别建模。E0 的四点有限差分最大绝对误差 1.92×10⁻⁸ 已验证这一右扰动空间雅可比，而本候选七个窗各一帧的**优化 6D 解析梯度**另做中心差分验证。

当前 `LidarPoseObservation` 对 base pose 使用 `r_p=z_base−(p−Rl)`、`r_R=Log(Rᵀ z_R)`，其位置 H 姿态块为 `R[l]×`，并以固定 `R_position=.25 I m²`、姿态标准差 1° 进入 Joseph 更新。它尚未接入点级残差。把上述点项改为紧耦合事件需要新 observation 类型与可重放的 source/map 版本，不能只把一个局部 Hessian 塞进现有 6D R。

## 信息级与位姿级的单次计数条件

**位姿路径（本轮）**：前端只以 Seed 初始化，目标 `E(T)` 内没有 `P_prior⁻¹` 或 prior 位姿惩罚；一个 scan 只输出一个 base pose `LidarMatch`。若后续测试融合，保留现有固定 R、相同 Header 和 observation identity，一帧只提交一次。这样没有显式重复加 prior 信息。不过配准关联、初始盆地和失败选择仍依赖 Seed，`LidarMatch` 与 prior **不严格独立**，固定 R 也未经本目标重新标定；局部收敛不能证明统计一致。

**信息路径（未来研究）**：对同一 scan 的点级目标，在 scan Header 的 replay prior 处重新关联/线性化，单次加入其梯度与合法的正半定信息近似；该帧不得再提交配准 pose。一个 scan 的多点共享地图误差、同一传感器姿态和结构，不能将每个 `r_j` 简单当 iid；须处理空间分组或经验相关、outlier/混合项的非高斯性，并校准尺度。前端若已求解 `P_prior⁻¹+Λ_scan`，输出是含 prior 的 posterior；把该位姿再作独立 pose Joseph 更新会把同一 prior 算两次。在线性高斯同 chart、同一先验与严格同一关联条件下，才可用 `Λ_scan=Λ_post−Λ_prior` 及相应信息向量相减抽出 scan 因子；当前接口、混合目标与历史 Hessian 资格都不支持直接这样做。

若前端 pose 噪声 `ν=z−x_true` 与后端 prior 误差 `e=x_true−x_prior` 有交叉协方差 `C=Cov(e,ν)`，创新为 `e+ν`，则 `S=P+R+C+Cᵀ`、最优线性增益是 `(P+C)S⁻¹`（忽略各自非线性 chart 项）。标准 `S=P+R` 只在 `C≈0` 有效。把先验用于优化或以后在前端使用 posterior P 会显著增加这种相关性风险。单纯用于候选搜索也有选择偏差，不能据此宣布完全独立。

## Header、消费时刻与 DelayedReplay

前端输入为 scan Header 的冻结 source/ROI，Seed 是实际首次消费时已发布状态；69 帧中 37 帧消费状态 Header **晚于 scan Header**。它不是严格 scan-time prior。任何因果点级预测/关联方案须定义输入事件截止 `t_cut≤t_scan`，记录 Seed/P 的状态序号、地图 epoch、已处理事件集合，并在该截止以前传播到 scan Header。不能拿配准完成后 atomic 更新中的 `prior_state_covariance` 反填前端，也不能直接用 `DelayedReplay::at(t_scan)` 作为 LiDAR 前态：该函数在同 Header 返回**已提交同时间最后事件之后**的状态，可能含本帧或其他后验。

`DelayedReplay::ingest` 按 sensor Header 排序，同 Header IMU 优先、其余按 ID，去重 Header/channel；迟到事件回滚前 checkpoint 并重算后缀，IMU 间隔不合法时整体回退。`ReplayResult.accepted` 只表明事件提交，是否真的融合看 `measurement_accepted`；晚到事件可能修订后缀决策，日志在线计数不是最终历史。若把点级 scan 事件放入 replay，它应携带 immutable source/hash、map hash/epoch、外参和算法版本；每次后缀重放要以当时 prior 重新计算残差与关联，或证明固定线性化仍在有效域。前端耗时已经过去，后端 replay 不会自动重跑 ROS 配准；不能伪造过去前端的 Seed/P 或把新结果插进同一个 scan 的第二个事件。

当前 research `LidarMatch` IDL 只携带 pose、原 scan Header、ID、backend、valid/converged、fitness/score/correspondence 可用性。pose.covariance 是未标定 provenance，adapter 将可用值转成 metadata；默认 Joseph 仍用固定 R。研究候选若未来进入真实回放，先在 `experimental/lidar_ros` 独立注册 backend 并显式标注 `fitness_available=false`（此目标的 score 不是 PCL NN fitness）；不改生产默认选择，仍需验证 atomic 和 legacy 双发布不会造成重复提交。

## 69 帧实际配准结果与决策

[同 Header 配对与敏感性 JSON](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/e2_gt_compare.json>) 使用同一精确冻结输入的离线 NDT C0 作基线。NM1 69/69 按自身优化停止条件收敛，迭代中位 10、最多 15，七个预选窗各一帧解析梯度与中心差分最大绝对差 `2.50×10⁻⁵`。这些是实现资格，不能证明几何目标正确。NM1 对 C0 的横向绝对误差改善总体中位 **2.31 mm**；≥5 cm 改善 12 帧、恶化 1 帧，但改善中 **10 帧来自同一个 85.8 s 窗**，另外 2 帧来自 145.2 s 窗，不能当作 12 个独立成功场景。

| GT 预选窗 | 帧数 | NM1 相对 C0 横向绝对误差改善中位 | ≥5 cm 改善/恶化 | NM1 XY 优于 Seed |
|---|---:|---:|---:|---:|
| 8 s 静止 | 10 | −0.21 cm | 0/0 | 10 |
| 49 s 高速弯 | 10 | −1.98 cm | 0/1 | 7 |
| 85.8 s 高速窗 | 10 | +7.35 cm | 10/0 | 9 |
| 94.9 s 普通弯 | 10 | +0.26 cm | 0/0 | 1 |
| 118.6 s 高速弯 | 10 | +0.37 cm | 0/0 | 0 |
| 145.2 s 普通弯 | 9 | +2.63 cm | 2/0 | 2 |
| 197.7 s 高速弯 | 10 | −0.02 cm | 0/0 | 5 |

全体仅 34/69 帧 NM1 XY 比 Seed 更准；118.6 s 窗为 0/10。它既能在 85.8 s 窗把较差的 NDT Match 拉向更好位置，也会在其他窗偏离本来更好的 Seed，故不能仅凭某窗“回到 prior”宣称方法整体有效。按现有同 Header GT 契约，Yaw 绝对误差比 C0 恶化 ≥.03° 有 7 帧；纵向 ≥.05 m 恶化有 16 帧，后者受已知共同约 .23 m 参考点差限制，只作相对配对信号。对评价坐标的横向 ±.05 m、Yaw ±.2° 人为扰动，≥5 cm 改善仍为 12 帧，恶化 0–1 帧；这只是**敏感性试算，不是 GT 误差上界**，也没有消除单窗集中问题。

NM1 优化单帧 P50/P95/max 为 **69.30/102.28/116.25 ms**，同输入 C0 为 **9.52/16.78/18.87 ms**；NM1 的数字已排除有限差分诊断，但尚未计入 map 场构建/PCD 读取，更不能代替端到端回调尾部。即使 69 帧都优化停止，当前速度也不足以无改造进入 20 Hz 生产节拍。**停止本项具体结构选择、固定常数与求解器组合；不为它事后调参数、改 R/P、增加融合门或做闭环。** 若未来再研究连续场，应先找能跨独立窗解释目标偏差且满足计算预算的新机制，再预登记新实验。

## 实验输入、资格与停止门

输入只取 E1 同次回放的 `capture_index_precise.csv`、69 个 source/ROI PCD 和同 Header `gt_pairs.csv`；原始 SIM bag、生产源码和生产地图均不写。候选不读 `gt_pairs.csv`，它只由独立评价脚本消费。七个窗预选、5 cm 横向改善辨识门、Yaw .03°/纵向 .05 m 回退门沿用 E1，未按 NM1 结果修改。固定常数见源码和上节，下一步若想改常数属于**新假设/新预登记**，不能对当前 69 帧事后寻优。

必要对照为同一精确 Seed/Source/ROI 的离线 NDT C0，以及 Seed 自身；分别比较相对 GT 的横向、纵向、Yaw，特别区分候选“从 NDT 拉回 Seed”与“实际超越 Seed”。按七个独立时间窗报告方向和最大退化；69 个相邻帧高度相关，不以 12/69 这类帧数直接晋级。评价坐标偏移敏感性已做，不能用约 .23 m 公共纵向参考点差对候选拟合消偏。当前跨窗效果和成本已经触发上述停止门；不修改 R/P 来挽救前端。

实验 CSV 包含 `frame/header_ns/map_hash`、点数/场格数/覆盖/pair、Seed 与终点 cost、迭代/收敛/解析梯度误差、优化毫秒和最终 base pose。局部 score 下降与 69/69 算法收敛只能证明目标被优化，不证明绝对地图正确。缓存按 map hash 隔离；构建成本和内存尚未计入 `align_ms`。需在独立窗口精度先通过后再评估 20 Hz、100 Hz、callback queue、`DelayedReplay` 后缀长度与尾部，避免把单帧离线计时当系统签核。

## 原生 FastVGICP 固定输入参照

另提供 [vgicp_fixed.cpp](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/vgicp_fixed.cpp>)，用固定 E1 `capture_index_precise.csv` 的 `source_file/map_file/seed_*` 调原生 FastVGICP **CPU**，不读取 GT、不改变本页 NM1 目标。它直接包含已冻结的 I10-P1 `fast_gicp` 模板实现；编译/单帧 smoke 通过，完整 69 帧与 GT 归属独立实验汇总。选择官方 CPU 默认的 KNN20、源/目标点协方差 `PLANE` 正则、`ADDITIVE` 目标 voxel、1.0 m 分辨率、`DIRECT1`、LM 最多 64 次外层和默认 10 次内层、平移停止 5×10⁻⁴ m、旋转矩阵元素停止 2×10⁻³，固定 4 线程。与 NDT 的 1.5 m/DIRECT7 不是单变量比较，而是方法级参照；不能把两个目标的原生分数、fitness 或局部 Hessian 裸数值等同。

runner 不再次降采样，输入 source/ROI 已分别经过前端 .8 m 体素。相同 `map_hash_fnv64` 连续帧保留同一个 target cloud、Kd-tree 与点协方差；地图变化则更新目标。CSV 分列 `source_load_ms/target_load_ms`（PCD 读入）、`source_prepare_ms/target_prepare_ms`（原生 `setInputSource/Target`，含 Kd-tree 准备）、`align_ms`（原生 align，含源/目标 KNN 协方差计算、每次清空并重建 voxelmap 与优化），`frontend_ms` 为准备加 align 的总和，不含 I/O、输入校验及诊断分数计算。地图缓存命中时 `target_prepare_ms=0`，其目标点协方差也被重用，但每次仍重建 voxelmap。`iterations` 是实际外层迭代次数（原生从零起的末次索引加一）。`native_mahalanobis_sum` 是原生多 voxel pair 加权和；`pcl_nn_mse` 是同 target 上的欧氏最近邻均方（m²），各自单列。该参照只比较前端配准终点与耗时，不自动作为可融合的独立 `LidarMatch` 或标定 R。
