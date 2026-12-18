# B2：T8 因果先验辅助 NDT 关联实测（2026-12-11）

## 裁决

在同一 T8 连续 89 帧冻结 Source/ROI/Seed 上，研究专用 B2 仅改变 NDT-OMP 的目标 Gaussian 邻域选择：保留原生 DIRECT7，按实际消费前已发布的 15×15 状态协方差，选择部分外圈体素。原生支持审计显示新增 **146,552** 个有效 point–Gaussian pair、使 **5,112** 个原本无 DIRECT7 支持的 source 点获得支持；但与同输入 A0 配对的绝对横向误差改善中位仅 **5.12 mm**，达到预设 **5 cm** 辨识门的改善/恶化均为 **0 帧**。XY 配对改善中位 **−3.34 mm**，Yaw 绝对误差配对改善中位 **−0.00238°**。本具体 3σ 轴向包围盒候选 **NO-GO 晋级**，不对其事后扫半径、不改 ESKF R/P 或生产路径。它证明先验可选择性恢复原生遗漏支持，但未证明恢复的是有益且独立的地图约束。

## 输入、因果性与数学

以下相对输入名均位于外置归档根目录的 `eskf_ndt_omp_t8_pass1_retry1/` 下；`capture/capture_index.csv` 与同级 `seed_trace.csv` 属于该 retry1 版本。

输入是有效 T8 retry1 的 89 帧 `capture/capture_index.csv` 中精确冻结的 .8 m Source、ROI 地图和实际消费 Seed，以及同次 `seed_trace.csv` 的状态/P。89/89 帧 Seed 状态 Header 唯一配对完整 15×15 对称半正定 P；状态 Header 比 scan Header 早 **3.840–830.208 µs**，发布到前端 Seed 接收的 wall-clock 差为 **8.860–56.755 µs**。状态 Header 与消费 Seed Header 的序列化差为 8–208 ns，状态姿态与 Seed 姿态一致；以本次 IMU→base 杆臂 `l=(1.465,−0.172,0.353) m`，`p_IMU−R l` 与消费 Seed base 位置相差不超过数微米。因此这是**前端消费时已可用、且早于 scan Header 的同状态 P**。它尚不是精确 `P(t_scan^−)`：Seed→scan 间的 IMU/过程噪声传播及事件截止未重建。B2 只把它用于搜索启发，不作为每点独立观测噪声、NDT Gaussian 方差或后端信息。

对于冻结 base 点 `q_i`，右扰动 15D 状态次序 `[δp,δv,δθ_body,δb_g,δb_a]`，令 `u_i=q_i−l`，则 `y_i=p_IMU+R u_i`，`J_i=[I,0,−R[u_i]×,0,0]`，`Σ_i=J_i P_seed J_iᵀ`，`r_{ia}=3√max(Σ_{i,aa},0)`。保留位置–姿态交叉项。所有半径在固定 Seed 一次性计算，在 NDT 迭代中不随估计位姿或后验重算；这使比较只有关联支持一个变量，但不是严格随当前位姿更新的不确定性传播。

研究 overlay 对每个迭代位姿的变换后 source 点先调用原生 `getNeighborhoodAtPoint7`，再仅在 3×3×3 一圈中的 20 个边/角格检查：该格 AABB 与点的轴向 `±r_i` 界相交、格在地图界内、原生叶有效且点数达到最小值才追加。无效/非有限半径不追加。P **从未进入 NDT 目标函数或其梯度/Hessian**；目标 NDT score、Gaussian 参数、梯度/Hessian 计算方式、优化器、1.5 m 分辨率、步长 .2、epsilon .01、35 次上限和 4 线程均沿用 A0。**DIRECT27** 无条件包含中心、六个面格、全部 20 个边/角格；B2 是 DIRECT7 加有界选择子集，不是 DIRECT27 或原生不含中心格的 DIRECT26。B2 使用每帧共享 P，逐点 `Σ_i` 之间高度相关，不能将新增 pair 当独立信息数量。

## 原生支持、实际配准与时间

研究 runner 使用同一冻结 source/map/seed 独立运行 A0 与 B2；按地图 hash 缓存目标，66 次命中、23 次重建。原生叶和 NDT Gaussian 资格审计覆盖全部 177,943 source 点：A0 DIRECT7 有 **405,257** pair，B2 增加 **146,552（+36.2%）**；B2 每帧新增 pair 中位 922、原先无支持而新增支持点中位 65。这里的 pair 是 **Seed 位姿下的有效关联资格**；runner 未记录每次优化迭代的新增 pair、指数 score 权重或方向梯度贡献，不能把这些计数解释成实际有效梯度/信息。先前 Python `>=6` 点占据 shadow 给出 146,550 pair，与原生计数差 2，正式数字以上述 C++ 原生审计为准。GT 只在事后审计：5,112 个新覆盖点中 2,665 个（52.1%）在 GT 位姿下得到 DIRECT7 的 `>=6` 点占据代理支持；该代理不能证明 B2 pair 是正确地图对应或具有正向优化影响。

89/89 A0 与 B2 都返回 converged，均由同一固定 Seed 启动。离线 A0 与当时在线 Match 位置中位差 0，最大 2.18 mm；这支持复现，但并非二进制逐位同一。与同 Header GT 配对，指标定义为 `|A0 误差|−|B2 误差|`：

| T8 连续时间段 | 帧数 | 横向配对改善中位 | XY 配对改善中位 | 新覆盖点 |
|---|---:|---:|---:|---:|
| A | 30 | +2.21 mm | −9.30 mm | 744 |
| B | 30 | +11.49 mm | +15.16 mm | 1,885 |
| C | 29 | +9.00 mm | −10.84 mm | 2,483 |
| 合计 | 89 | +5.12 mm | −3.34 mm | 5,112 |

这三个是**同一 T8 弯道的相邻时间分段**，不能当三处独立场景。全段 5 cm XY 改善/恶化为 5/3 帧；横向 5 cm 改善/恶化为 0/0。A0/B2 各自横向绝对误差中位分别 80.99/71.93 mm，XY 中位 397.67/377.03 mm；这些“各自中位之差”不能替代上表的逐帧配对中位。GT 沿用 E1 的 NED→ENU、同 Header 插值及 base 参考点，公共纵向参考偏差未消除，不据此声称绝对地图厘米级精度。

| 计时口径 | A0 P50/P95/max | B2 P50/P95/max |
|---|---:|---:|
| `align_ms` | 2.330/10.647/12.324 ms | 2.938/11.480/14.820 ms |
| `frontend_ms`（B2 含点协方差准备） | 2.330/10.647/12.324 ms | 3.655/12.117/15.759 ms |
| 目标地图重建，缓存未命中才有 | 0/12.299/14.373 ms | 0/12.551/14.148 ms |

`frontend_ms` 排除 PCD 读取、原生支持诊断和目标地图重建；本次 target 重建 23 次，不可把零命中帧均值当完整回调耗时。B2 点协方差准备 P50/P95/max 为 .515/.873/1.110 ms。单机离线时间未覆盖 ROS 队列、IMU/ESKF/DelayedReplay、地图发布及 20 Hz/100 Hz 系统尾部。两个 arm 的 `setInputSource` 准备很小且未单列；因此上述 frontend 仍不是严格全调用栈计时。

## 固定更新融合路线的独立可行性

现有 T8 89 帧和 E1 69 帧已有 source/map/seed/GT；T8 另有消费前同状态 P，E1 的 37 帧 Seed Header 晚于 scan。进一步检查 T8 retry1 的 `output/output_0.mcap` 发现 `/localization/eskf/lidar_observation` 的**配准后 diagnostic** 实际导出了 scan Header 后端更新**前**完整 15×15 P、6×15 H、6D innovation、6×6 R/S 与 15×6 K；`events.csv` 本身只保存 innovation/R 对角与 NIS，不能据它否认 scan-prior P 的存在。此 scan prior 适用于**离线后端更新复核**，不等于前端消费时已经可用的 Seed/P，更不能倒灌 B2 关联。frame 1055 已用这份实际记录完成相同 6D NDT pose 因子一次更新的 pose-Joseph、信息形式、相关 6D 残差重表达比较，包含右扰动 reset 与同 Header GT；详见 [15 单帧固定更新](15_T8_SINGLE_UPDATE_EQUIVALENCE.md)。三路互斥、数值等价，是既有更新的代数检查，并非三个新融合事件或原生 NDT 点级因子比较。

目前 artifact **仍缺**前端消费 Seed→scan 的严格因果事件截止和 P 传播记录、可信的点/地图联合噪声标定、可重放 map/source 身份的单帧点级因子以及 B2/NDT 非凸目标的合法 PSD scan 信息。后端 diagnostic 的真实 scan-prior P 已解决**这一帧离线固定 pose 因子的先验缺口**，未解决这些点级/在线资格。不能由一帧代数等价直接推出在线 ESKF 精度收益、原生点级重复计数已消除或固定 R 应修改。更完整的数学/DelayedReplay 条件见 [13 融合设计](13_NEW_METHOD_FUSION_DESIGN.md)。

## 复现与归档

[B2 manifest](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_manifest.json>) 收录实际输入、runner、研究 overlay、二进制及输出的 SHA-256。

源码：[B2 runner](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/b2_t8_align.cpp>)、[NDT 研究 overlay](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/b2_overlay/pclomp/voxel_grid_covariance_omp_impl.hpp>)、[支持 shadow](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/b2_t8_support.py>)、[GT 评价](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/b2_t8_eval.py>)、[GT 支持事后检查](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/b2_t8_gt_support.py>)。研究代码在 repo 的 `research/` ignored 目录，生产 NDT-OMP/ESKF 源码及默认配置均未修改。

外置归档根目录：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/`，冻结输入在 `capture/`，输出为 [`analysis/b2_t8_align.csv`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_align.csv>)、[`b2_t8_gt_compare.json`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_gt_compare.json>)、[`b2_t8_gt_support.json`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_gt_support.json>) 与 [`b2_t8_support.json`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/b2_t8_support.json>)。CSV/GT 比较 SHA-256 分别为 `bc4f78afab7d4fef8b1648284cfbd6ba0d276ac78710f3edf0a1de68a21f77c7` / `f6fdb98835de9a73dfca5c53fe0fb86720a9295251cdc5ca886df1ed52e41cab`；冻结 `capture_index.csv` / `seed_trace.csv` 为 `cfbc0c578474ec715d339dea3594f884c91c472179a8b975073a9ab8e157adb7` / `4948f6db695c7cebcb34d854c3426e74b6d756a77789aee246d5a41be9258d2f`。编译依赖原版 NDT-OMP `.cpp`、本研究 overlay 头文件及本地 PCL，执行 `b2_t8_align capture_index.csv seed_trace.csv output.csv`；GT 文件只由独立评价脚本读取。

## T8 unsigned point-set distance lattice and continuous NDT mask screen (2026-12-11)

This is a bounded follow-up to the B2 evidence, not a signed TDF experiment. The field is the unsigned Euclidean distance to the nearest point in each frozen .8 m-preprocessed local ROI, sampled into a 0.5 m lattice, trilinearly interpolated, truncated at 4 m, and optimized with a 1 m Huber loss. It contains no ray carving, inside/outside sign, visibility/free-space model, or continuous reconstructed surface. Each local grid covers the Seed-transformed source bounds plus 14 m in XY and 5 m in Z; the grid is not a full map. The source and target are the exact frozen source/ROI PCDs, Seed and Header; GT was used only after optimization. No prior term entered the objective.

Synthetic qualification used 1,000 plane queries and 236 corner queries kept away from the nondifferentiable bisector. Plane max value/analytic-gradient/finite-difference-gradient errors were 4.4e−16 m / 5.6e−16 / 4.6e−12; corner errors were 3.3e−16 m / 3.3e−16 / 2.6e−12. These verify interpolation and gradient implementation on the tested smooth regions; they do not verify surface reconstruction quality.

Three normal T8 sentinels (events 1/45/89; frames 1011/1055/1099) all converged. Values below are raw absolute GT errors; “A0−UDF” is defined as A0 error minus UDF error, so positive means UDF improved.

| Frame | A0 abs lateral / XY / abs yaw | UDF abs lateral / XY / abs yaw | A0−UDF lateral / XY |
|---|---:|---:|---:|
| 1011 | 6.52 cm / 47.07 cm / 0.0185° | 3.69 cm / 51.05 cm / 0.0011° | +2.83 cm / −3.98 cm |
| 1055 | 8.31 cm / 39.48 cm / 0.0957° | 2.45 cm / 36.97 cm / 0.0519° | +5.86 cm / +2.51 cm |
| 1099 | 3.80 cm / 11.20 cm / 0.0020° | 3.17 cm / 6.95 cm / 0.0126° | +0.63 cm / +4.24 cm |

Per-frame field precompute took 5.91–12.35 s for 4.48–7.08 million voxels; query accumulation took 16.4–27.9 ms and total align wall time 22.9–38.0 ms. The build dominates, so this implementation stops at three normal sentinels. There are no masked-UDF results and no continuous-T8 UDF robustness claim.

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


### UDF masks and E1 VGICP covariance-source screening (2026-12-11)

A three-sentinel UDF screen (Frames 1011/1055/1099) reused one in-memory field per frame across normal, manifest random50, and forward ±30° gap source sets. Field build was 5.88–11.85 s/frame; normal and gap converged 3/3, random50 2/3. GT changes were mixed frame-to-frame; this remains one-bend method sensitivity evidence, not independent robustness. See external `udf/t8_udf_mask_screen.json`.

A separate three-frame E1 FastVGICP covariance-source ablation passed one-to-one finite-raw-to-frozen-centroid qualification (<0.1 mm) and compared native centroid KNN20 PLANE covariance with raw cropped moments inside the same native K20 physical radius. Target, source centroids/cardinality, Seed, and optimizer were fixed. The raw-moment arm converged 2/3 and had larger total front-end cost due to raw KDTree/covariance work; GT XY improved modestly in all three selected frames, but this small older-window screen does not establish robust benefit. Evidence: external `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_cov_source_2026-12-11/REPORT.md`.
