# 新方法固定输入实验与 SIM-0 T8 短窗（2026-12-11）

后续同输入 B2 实际配准已完成，见 [14 T8 因果关联](14_B2_T8_CAUSAL_SUPPORT.md)；本页下文“B 尚未运行”仅指写作本页时的阶段状态，当前裁决以 14 为准。

## 结论

本轮完成了三类可归因实验：原生 FastVGICP CPU 在 E1 的 69 帧精确冻结输入上与原 NDT-OMP C0/同 Header GT 对照；SIM-0 地图轨迹确认的 8 号弯 T8 连续短窗采集及 NDT 基准核验；另在预登记 E1 frame 1165 上对 NDT-OMP 与 FastVGICP 做八类单帧受控输入扰动。连续 surfel 场 NM1 沿用前轮 69 帧结果。当前没有候选达到 E1b/融合闭环准入。

主要裁决：

- **VGICP：方法级参考后端 GO，当前配置不晋级。** 69 帧横向绝对误差中位改善 2.53 cm、XY 中位改善 3.62 cm，但场景差异很大，横向至少 5 cm 改善 11 帧、恶化 1 帧；绝对 yaw 误差中位恶化 0.0136°，高速弯与普通弯存在误差交换。53/69 达到库停止条件，16/69 未达到。前端总准备加配准 P50/P95/max 为 26.0/113.0/138.7 ms，超过 20 Hz 周期长尾预算。该结果说明 VGICP 几何表达可能有价值，不构成其原理 NO-GO；需有约束地优化实现/配置后用独立连续窗复验，不能将当前输出直接送入 ESKF。
- **NM1 连续多平面场：本实现 NO-GO 晋级。** 沿用上一轮：收益集中在一个窗口，横向总体中位只改善 2.31 mm，且 align P50/P95/max 69.3/102.3/116.3 ms。该结果不否定所有连续距离场。
- **B 预测协方差辅助关联：T8 的因果输入记录已具备，候选精度尚未验证。** E1 69帧仍有 37 帧消费状态 Header 晚于 scan；本轮 T8 的 89/89 Seed Header 均早于 scan，且完整 15×15 P 与 Seed 状态时间戳在序列化精度内匹配，P 发布比前端 seed 接收早 8.9–56.8 µs。可用该 T8 数据做前端消费时刻的因果 B-only 关联候选；它不是已传播到 scan Header 的严格 scan-time prior，Seed Header 至 scan Header 还差 3.8–830 µs，需传播时只使用该区间当时可用的 IMU/过程模型。本轮尚未运行 B-only 对照，也不改变 R/P。
- **T8 NDT 基准采集有效。** 纠正融合订阅配置后一次 114 s SIM-0 前缀得到 89 个连续冻结帧，覆盖 T8 地图轨迹标记附近相对 bag 103.09–111.99 s 的连续时间段；零丢帧、89/89 valid/converged、三路原始 LiDAR 输入与 `/flyeagle` topic 订阅均核验。首轮错误订阅 `/sensor/lidar_*` 的空采集判 `ENGINEERING_INVALID`，不计算法证据。

## FastVGICP：统一 E1 输入对照

FastVGICP 使用本地固定版本 `fast_gicp`，CPU 原生配置 KNN20、PLANE 点协方差正则、ADDITIVE target voxel、1 m VGICP resolution、DIRECT1、4 线程、LM 最多 64 次；输入仍是精确冻结的 .8 m Source/ROI/Seed。对照为同帧 E1 C0 OMP 终点与 `gt_pairs.csv`，不是在线捕获 Match。GT 不进入算法。PCL NN MSE、原生 Mahalanobis 目标和 NDT fitness 语义各异，不以裸分数横比。

| 指标 | 69 帧结果 |
|---|---:|
| FastVGICP 停止条件 | 53 ACCEPT / 16 NOT_CONVERGED |
| 横向绝对误差改善中位（C0−VGICP） | +0.0253 m；≥5 cm 改善/恶化 11/1 |
| XY 绝对误差改善中位 | +0.0362 m；≥5 cm 改善/恶化 30/17 |
| Yaw 绝对误差改善中位 | −0.0136°（中位变差）；≥0.03° 改善/恶化 3/17 |
| align P50/P95/max | 25.20 / 98.14 / 115.67 ms |
| frontend 准备+align P50/P95/max | 25.96 / 113.02 / 138.69 ms |
| NDT C0 align P50/P95 | 9.52 / 16.78 ms |

69 帧分布在 7 个已有短窗，不能当作 69 个独立场景。开头静止窗 XY 改善明显，但绝对横向收益很小；弯道窗有改善也有回退，其中窗口5纵向及 XY 明显恶化。没有跨多个独立高速弯窗的横向稳定收益，Yaw 退化及 16 帧未收敛足以阻止晋级。原生迭代列来自先前 smoke 计数口径，原库返回末次迭代零起索引；结果 CSV 的迭代数读作 `原列+1`，最多 64，不影响收敛标志和位姿结果。

## 受控扰动：单帧机制检查

在 E1 frame 1165（窗口4）预先固定随机种子 20261211、掩码定义与相邻目标帧。八个条件均使用同一帧 GT，只用于敏感性，不做跨场景鲁棒性结论。删点条件是 source 掩码，不能等同于帐篷遮挡；地图错位对照另有相邻 ROI（中心约 1.5 m）及明确 x 平移 2 m 两种。

| 条件 | NDT GT XY / 横向 / yaw 绝对误差 | VGICP GT XY / 横向 / yaw 绝对误差 | VGICP 停止 |
|---|---|---|---|
| 完整点云 | 0.101 / 0.071 / 0.056° | 0.157 / 0.063 / 0.071° | 未收敛，触及 64 次 |
| 随机删 50% | 0.092 / 0.064 / 0.052° | 0.372 / 0.092 / 0.086° | 收敛 |
| 去掉左侧 y>0 | 0.091 / 0.045 / 0.148° | 0.058 / 0.057 / 0.182° | 收敛 |
| 去掉右侧 y<0 | 0.094 / 0.010 / 0.058° | 0.032 / 0.030 / 0.014° | 收敛 |
| 去掉前向±30° | 0.086 / 0.062 / 0.053° | 0.163 / 0.065 / 0.078° | 未收敛，触及 64 次 |
| Seed 左移 0.25 m、Yaw +1° | 0.155 / 0.063 / 0.065° | 0.157 / 0.063 / 0.078° | 收敛 |
| 相邻 ROI（约 1.5 m 中心变化） | 0.101 / 0.071 / 0.056° | 0.157 / 0.063 / 0.071° | 未收敛，触及 64 次 |
| ROI 平移 x=2 m | 1.859 / 0.151 / 0.047° | 2.138 / 0.142 / 0.071° | 未收敛，触及 64 次 |

这些三个子窗只是时间分段，没有将其单独标定为弯道的入弯、弯心和出弯几何阶段。横向是同 Header GT 航向切线构造的投影，列中 yaw 是姿态误差；纵向共同参考点偏差仍按 SIM-1 约定存在。单帧左右删点结果方向不同，说明缺失方向改变了所保留几何约束；不能据一帧称某后端更鲁棒。VGICP 即使停止条件通过，也可能比 NDT 更远离 GT（随机删点尤其明显）。地图错位时两者都可给出明显错误结果；本试验没有建立稳定错误分支检测机制。

## SIM-0 T8 固定输入

T8 通过环境 `TbsRight.turns` 第8弯及其 progress=0.91516，对地图边界与 GT 轨迹确认，不以旧异常窗时间推定。有效 retry1 manifest 固定 SIM-0 bag、地图 hash、GT 不在线、冻结 Header 区间、Source/ROI/Seed 和启动配置；派生文件保存外置卷。`e2_t8_gt_eval.py` 复用 E1 的 NED→ENU、姿态变换及 1.5 m/0/0.31 m base 参考点转换，按 scan Header 插值原始 GT；最大 GT bracket <30 ms。`states.csv` 与 `seed_trace.csv` 包含全 15×15 P；89/89 实际消费 Seed 状态 Header 均早于 scan（差 −0.830 至 −0.00384 ms），seed_trace 状态 Header 与 capture Seed Header 的最近差为 8–208 ns。故这个 T8 短窗保存了与实际消费 Seed 一致、在消费前已发布且早于 scan Header 的因果状态/P，可用于消费时刻的离线关联候选；若算法要求精确 scan-time prior，还需明确传播 Seed/P 穿越 0.004–0.830 ms 的过程。不能把它外推到 E1 七个旧窗口。Yaw/横向为轨迹切线参考，不是地图契约绝对精度证明。

| 区段 | 帧 | Match 横向绝对误差中位 | Seed 横向绝对误差中位 | Match XY 中位 | Seed XY 中位 |
|---|---:|---:|---:|---:|---:|
| 时间段 A，103–106 s | 30 | 9.91 cm | 10.34 cm | 48.53 cm | 42.61 cm |
| 时间段 B，106–109 s | 29 | 6.53 cm | 21.61 cm | 42.40 cm | 44.66 cm |
| 时间段 C，109–112 s | 30 | 5.32 cm | 7.21 cm | 26.26 cm | 27.18 cm |
| 合计 | 89 | 7.96 cm | 11.10 cm | 39.77 cm | 42.36 cm |

Match 横向误差中位随入弯→弯中→出弯下降，而二维误差仍受约 0.3–0.5 m 纵向共同偏差主导。这是 T8 NDT 基准机制证据，不能据其横向较好称整个绝对地图匹配已准确。该短窗 source 点数 625–4071；原始三雷达点云存在于 bag，但逐点时间字段不在消息中，故本轮不验证 CT-ICP/DLIO 的逐点连续时间去畸变。

## 历史继承、数据与下一步

论文—官方源码—本地工程对应、VGICP 与 VoxelMap/GenZ/FilterReg/连续场/CT-ICP/DLIO/先验地图紧耦合比较见 [11 方法审查](11_NEW_METHODS_REVIEW.md)。融合架构及点残差 15D 右扰动 Jacobian、共享 pose covariance、DelayedReplay 时间契约见 [13 融合设计](13_NEW_METHOD_FUSION_DESIGN.md)。

外置数据根：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/`。关键文件：`analysis/fastvgicp_frozen69.csv`、`analysis/t8_gt_pairs.csv`、`perturbations_2026-12-11/perturbation_manifest.json`、各 `*_ndt_align.csv` 与 `*_vgicp.csv`。可复用 GT 工具：[e2_t8_gt_eval.py](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e2_t8_gt_eval.py>)。源代码/runner、输入和输出校验清单见 11、13 及外置实验 manifest。

建议下一主攻顺序：先在 T8 同一冻结输入上分别验证（1）NDT＋因果 15D P 选择性扩展关联，（2）FastVGICP，以保持单变量归因；再根据横向/Yaw GT 配对、错误关联和耗时决定是否进入独立连续窗。FastVGICP 还需针对 yaw、长尾和未收敛检查协方差邻域/voxel 构建、迭代重线性化与停止判据；P 辅助关联必须使用实际消费前、同状态版本的 prior P，不能用 posterior 或每点独立噪声近似。随后再评估固定先验地图离线多尺度/多结构 target voxel。概率完整协方差 mixture、神经距离场、紧耦合 map factor 暂不因论文可行而直接实现。T8 retry1 尚未对 VGICP/NM1/B 候选做同输入 align；这是进入 E1b 前的必要补充。当前候选无 E1b、固定观测融合或 ESKF 闭环 GO。

## T8 unsigned point-set distance lattice and continuous NDT mask screen (2026-12-11)

This is a bounded follow-up to the B2 evidence, not a signed TDF experiment. The field is the unsigned Euclidean distance to the nearest point in each frozen .8 m-preprocessed local ROI, sampled into a 0.5 m lattice, trilinearly interpolated, truncated at 4 m, and optimized with a 1 m Huber loss. It contains no ray carving, inside/outside sign, visibility/free-space model, or continuous reconstructed surface. Each local grid covers the Seed-transformed source bounds plus 14 m in XY and 5 m in Z; the grid is not a full map. The source and target are the exact frozen source/ROI PCDs, Seed and Header; GT was used only after optimization. No prior term entered the objective.

Synthetic qualification used 1,000 plane queries and 236 corner queries kept away from the nondifferentiable bisector. Plane max value/analytic-gradient/finite-difference-gradient errors were 4.4e−16 m / 5.6e−16 / 4.6e−12; corner errors were 3.3e−16 m / 3.3e−16 / 2.6e−12. These verify interpolation and gradient implementation on the tested smooth regions; they do not verify surface reconstruction quality.

Three normal T8 sentinels (events 1/45/89; frames 1011/1055/1099) all converged. Values below are raw absolute GT errors; “A0−UDF” is defined as A0 error minus UDF error, so positive means UDF improved.

| Frame | A0 abs lateral / XY / abs yaw | UDF abs lateral / XY / abs yaw | A0−UDF lateral / XY |
|---|---:|---:|---:|
| 1011 | 6.52 cm / 47.07 cm / 0.0185° | 3.69 cm / 51.05 cm / 0.0011° | +2.83 cm / −3.98 cm |
| 1055 | 8.31 cm / 39.48 cm / 0.0957° | 2.45 cm / 36.97 cm / 0.0519° | +5.86 cm / +2.51 cm |
| 1099 | 3.80 cm / 11.20 cm / 0.0020° | 3.17 cm / 6.95 cm / 0.0126° | +0.63 cm / +4.24 cm |

Per-frame field precompute took 5.91–12.35 s for 4.48–7.08 million voxels; query accumulation took 16.4–27.9 ms and total align wall time 22.9–38.0 ms. The build dominates, so this implementation stops at three normal sentinels. At the initial three-normal-sentinel cutoff there were no masked-UDF results. A later three-sentinel mask reuse screen is appended below; it remains one-bend sensitivity evidence, not continuous-T8 or independent robustness validation.

A separate NDT A0-only screen ran six conditions over all 89 continuous T8 Headers, with exact frame+Header pairing to the same GT. Every condition converged 89/89. Conditions were normal; uniform random half retained (seed 20261211+event id); delete sensor-frame y≥0; delete y<0; remove forward azimuth ±30° around +x; and that combined random/gap mask with a fixed Seed shift of sensor-left +0.25 m and local yaw +1°. No P was consumed by the A0-only runner, including the synthetic-offset case.

| Condition | GT abs lateral median | GT XY median | abs yaw median | Paired lateral improvement median vs normal | ≥5 cm improved / worsened | Align P50 / P95 |
|---|---:|---:|---:|---:|---:|---:|
| Normal | 8.10 cm | 39.77 cm | 0.0381° | — | 0 / 0 | 7.50 / 10.69 ms |
| Random 50% | 7.92 cm | 38.64 cm | 0.0397° | −0.08 cm | 1 / 0 | 6.86 / 9.18 ms |
| Delete y≥0 | 5.83 cm | 48.05 cm | 0.0683° | −0.29 cm | 22 / 23 | 6.92 / 9.64 ms |
| Delete y<0 | 10.17 cm | 38.89 cm | 0.0806° | −0.86 cm | 5 / 28 | 6.97 / 10.13 ms |
| Forward ±30° gap | 9.86 cm | 34.87 cm | 0.0629° | −1.95 cm | 6 / 18 | 6.73 / 9.27 ms |
| Random+gap+Seed offset | 9.94 cm | 34.26 cm | 0.0694° | −1.61 cm | 7 / 21 | 6.49 / 8.80 ms |

All median paired lateral changes are near zero or adverse, while per-frame tails vary by mask direction. This is one continuous bend and a deterministic input sensitivity screen, not a cross-scene robustness claim. The shared retained-index manifest, source-file hashes, derived PCDs, standalone A0 runner and all results are in external `phase_adaptive_ndt_t8_udf_u1_2026-12-11/`; the top-level `t8_udf_mask_experiment_manifest.json` hashes the 468 packaged artifacts. Detailed per-frame results are in `masks/t8_mask_ndt_results.json`; UDF raw values and timings are in `udf/t8_udf_results.json`.

The earlier FastVGICP comparison still has no same-point-budget source-covariance ablation: its E1 69-frame run uses the same frozen .8 m source cardinality as A0, but PLANE source covariance is always enabled. No matched run changes only source covariance while holding point set, target, Seed, optimizer and point count fixed.


## Follow-up: source covariance ablation and UDF mask reuse screen (2026-12-11)

A bounded FastVGICP source-covariance-source ablation used E1 frozen frames 60/933/1915. Raw CDR was deserialized, finite points removed, captured crop applied, and 0.8 m voxel centroids assigned to frozen source centroids by unique SciPy cKDTree matching (equal cardinality; maximum residual 10.2–11.1 µm under a predeclared 0.1 mm threshold). Both arms held centroids/cardinality, map, Seed, target covariance path, and optimizer fixed. Arm A used native centroid KNN20 PLANE covariance. Arm B used raw cropped point moments inside each centroid’s native KNN20 physical support radius, followed by the same PLANE regularization; raw support counts varied and are not a fixed-K experiment. Native converged 3/3; Arm B 2/3 (frame 60 hit 64 iterations). Native total frontend was 49.8/99.0/75.0 ms; raw arm totals including raw KDTree and covariance preparation were 84.8/129.7/107.9 ms. Paired GT XY errors (native→raw) were 20.11→19.72 cm, 22.21→19.07 cm, 9.78→9.19 cm; yaw errors 0.051→0.059°, 0.016→0.017°, 0.046→0.040°. Three frames on older E1 windows do not establish robustness; one raw-covariance result did not converge. External evidence and hashes: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_cov_source_2026-12-11/REPORT.md`, `cov_source_3frames.csv`, `paired_gt_results.csv`, and `qualification.json`.

A separate UDF sensitivity screen used T8 events 1/45/89 (Frames 1011/1055/1099), normal, the exact manifest random50 PCDs, and exact forward ±30° azimuth-gap PCDs. No UDF field had been persisted to disk; the field was built once per frame and reused in memory across all three conditions because map target and normal-Seed domain were unchanged and masked points are subsets. Build took 5.88–11.85 s per frame, shared among conditions. Convergence was normal 3/3, random50 2/3 (one 60-iteration limit), azimuth gap 3/3. Paired GT errors varied in direction by frame: normal→random50→gap XY/lateral absolute were 1011 51.05cm/3.69cm→52.99cm/1.95cm→49.50cm/1.84cm; 1055 36.97cm/2.45cm→35.24cm/3.00cm→39.05cm/4.28cm; 1099 6.95cm/3.17cm→20.42cm/3.29cm→10.05cm/2.57cm. This is one bend, not independent robustness validation; it does not change the three-normal-sentinel UDF claim. Details: external `phase_adaptive_ndt_t8_udf_u1_2026-12-11/udf/t8_udf_mask_screen.json`.

The next bounded stage completed a **disk-cached UDF align over the full 89-frame T8 window**, exact continuous random 5/10/20% source deletion, three fixed-world extra/occlusion counterfactuals, and one geometry-factor update. These results supersede the earlier “UDF has no continuous T8 or masks” status but do not supersede its independent-scene limitation. The fixed-grid objective is still unsigned nearest-point distance, not signed TDF. Full tables, acceptance/convergence separation, cache domain/cost and NO-GO limits are in [16 NDT/UDF cache, mismatch and geometry results](16_NDT_UDF_CACHE_MIXTURE_AND_GEOMETRIC_UPDATE.md); external structured outputs are under `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_t8_udf_u1_2026-12-11/udf/t8_cached/` and `world_mismatch/`.
