# Adaptive-NDT E1-R：关联、Source 压缩与精度传递（2026-12-10）

## 结论

复用 E1 的七窗 69 帧同 Header GT、精确冻结 Source/ROI/Seed、同次 MCAP/ESKF 事件及 P；**没有重放 SIM-0**。已做两项单变量实际 NDT align：原生 DIRECT26 替换 DIRECT7，以及研究 overlay 中严格包含 DIRECT7 的 27 格超集。DIRECT7 确实遗漏 Gaussian 候选，但超集增加的约 1.5 万 pair/帧、约 14.6% 的指数权重未带来可辨识正常高速弯精度收益。**DIRECT27 作为直接扩大搜索候选 NO-GO**；原生 DIRECT26 更差且不是超集。69 帧只用于配对机制筛选，不用于稳定 P95 验收；E1b/E2/E3 未准入。

更重要的瓶颈定位：两个正常高速弯窗（118.6 s、197.7 s）实际 NDT Match 横向绝对误差中位分别约 **10.6/9.4 cm**，同 Header 的 LiDAR 更新前 ESKF prior 约 **1.6/1.9 cm**，对应 Seed 约 **0.8/1.3 cm**。Match 在这些窗把位姿从较准确的 prior 拉向较差位置；原有 ESKF 增益较小，单帧位置修正约 1 cm，反而减轻误差传递。窗口 85.8 s（约 50 m/s）也出现 prior 约 4.0 cm、Match 约 14.2 cm。当前最直接的精度问题是**正常场景配准目标/关联或地图与 GT 契约的系统偏差**，尚不能确定是哪一个构成绝对真因；没有证据支持为保住前端候选而改 R/P。

结构化结果均在[外置 E1 目录](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10>)的 `analysis/e1r_b1_compare.json`、`e1r_b1_27_align.csv`、`e1r_b1_27_path.csv`、`e1r_source_audit.json`、`e1r_lidar_updates.json`、`e1r_transfer.json`、`e1r_summary.json`。工具源码位于[研究目录](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210>)；生产源码/默认配置/原始 bag 没有更改。继承 [09 E1](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md) 的 GT 坐标契约、约 .23 m 共同纵向偏差和绝对精度上界未知限制。

## C1 收口与历史边界

直接复算原 `c_only_align.csv`/`c_only_gt.json`：C1 在 59 个被选中平面帧中全部低于原定 5 cm 横向改善门槛。窗 1/2/3 的逐帧横向绝对误差最大变动约 .66/2.12/.50 mm，符号混杂；窗 4/5/6 终点无动作。Yaw 变化为千分之一度以下量级，没有独立场景一致收益。这是**终点基本无影响**，不是稳定但较小的精度增益；不重跑变薄或扫比例。历史 CUDA .6 m 目标虽改善两帧却使六个正常代理帧大幅恶化；DIRECT7 边界跳变和错误 Seed 收敛已有反例。本轮关注新增同 Header GT 条件下的直接关联机制，未重做历史参数扫描。可靠平面大多已薄、宽 Gaussian 未必是遗失的薄面，停止普遍法向强化假设。

## B1：原生 DIRECT26 与真正超集 DIRECT27

源码核对 [PCL `getAllNeighborCellIndices`](</usr/include/pcl-1.14/pcl/filters/voxel_grid.h:120>)只返回周围 **26** 格，不含点所在格；NDT-OMP 的 [DIRECT7](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/voxel_grid_covariance_omp_impl.hpp:415>)含中心格及六个轴向邻格。因此原生 DIRECT26 是**替换**，不是 DIRECT7 的超集。研究 overlay 仅把查询改成中心+原生 26 格，称为 DIRECT27；所有 Gaussian、Source、ROI、Seed、分辨率、优化器及线程数冻结。原生库和 overlay 库跑 DIRECT7 的 69 帧 score、终点、迭代数、pair 完全相同。overlay 源/程序 SHA256 分别为 `8323ec51...` / `afa81b91...`，源和构建在外置目录。

| 单变量 align | Seed 处额外 pair 中位 | 新增指数权重占总权重中位 | 横向≥5 cm 改善/恶化 | 耗时 P50/P99 |
|---|---:|---:|---:|---:|
| A0 DIRECT7 | — | — | — | 9.79/18.13 ms |
| 原生 DIRECT26（失中心） | 15,087，同时失去中心 pair | 26.9%（候选内部占比） | 6/26 帧，恶化分布六个窗 | 59.82/104.76 ms |
| DIRECT27（真实超集） | 15,087；有效 source 覆盖中位 +170 | 14.6% | **0/2 帧**，恶化两帧同属一个窗 | 12.40/23.58 ms |

DIRECT27 69/69 收敛；新增 pair 的平均 Mahalanobis q 中位约 22.3，虽多数单 pair 被指数抑制，数量使总权重并不可以忽略。Seed、原 Match、GT 三个位姿均计算了关联身份、覆盖、q、指数权重、原生 score/梯度/Hessian，并保存逐轮路径。GT 在所有七个窗的原始与扩大目标上都没有取得高于原 Match 的 score；**这不是 GT 错误证明**，因为地图与 GT 仍有纵向参考点共同偏差且优化目标自身可能偏置。DIRECT27 各窗横向中位改善约 +6.4、−3.4、+3.7、−3.6、−8.6、−45.8、−5.6 mm；无跨场景可辨识收益，两帧恶化≥5 cm。因此停止“无选择地扩大到 27 格”，不再扫无界半径或把 3σ 支持直接并入优化。新增关联中的有效/错误结构仍需能独立识别的条件，不能凭数量或 GT oracle 事后挑选。

## B2：预测 P 的可用性与作用空间

沿用 69/69 实际消费 Seed 与完整 P 的唯一配对。37 帧状态 Header 晚于 scan Header；已发布的 scan-time 候选状态虽均可找到，中位滞后 8.49 ms、最大 20.18 ms。车前 40 m 点的该候选与实际消费状态传播标准差相对差中位约 .41%、最大约 1.95%；**数值接近不构成因果合法性**。同次 MCAP 的 atomic LiDAR 更新含该观测 Header 的 `prior_state_covariance`、K、R、innovation，但它在前端配准之后产生，不能回填为在线关联时可用的 P。当前只有“消费时同状态 P 可取得”的契约；严格 scan-time 状态/P 预测与输入事件截止仍需定义。

DIRECT27 已证明额外 pair 可显著改变目标，却未带来正常精度收益，且广泛增加低价值支持；B2 若以后进入实际候选，必须先证明 P 可以**选择性**保留正确结构、减少错误额外 pair，并在实际消费时使用同版本因果状态。当前 **数学/工程接口有作用空间，B2-only 精度证据不足**；本轮没有把每点 `JPJᵀ` 当独立观测噪声、没有改 ESKF R/P 或默认质量门。

## C3：Source 信息压缩

已核对实际研究运行链：fused `base_link` 点云（SIM-1 仿真融合，不能直接等同实车逐点 deskew）→CropBox `x±100/y±35/z[1,15]`→`.8 m` VoxelGrid→固定随机种子、最多 5000 点。读取七个控制帧原始 fused CDR 和精确 source PCD 后，独立 `.8 m` 唯一体素数与 source 点数在未封顶窗**逐帧相等**。七窗控制帧分别为约 97k–132k fused、16k–41k ROI 内、1,741–5,274 个体素。69 帧仅 **10 帧**命中 5000 上限，集中在普通弯/中速窗；两个 36 m/s 高速弯窗和约 50 m/s 窗均未命中。对控制帧，随机封顶仅进一步删除约 101/274 个体素（窗 3/5）；故随机封顶不是这些高速弯窗的主要约束损失来源。

VoxelGrid 把大量密集近距回波压为每体素一个质心，同时相对提高远距/稀疏点比例。例如 50 m/s 控制帧 ROI 内 22,110 点→2,264 点，左侧点比例 .314→.297、>40 m 比例 .178→.534。该压缩可能舍弃体素内部表面结构，但已有快照只显示数量/覆盖，**尚未证明被舍弃点具有有益的独立梯度或能改善 GT 配准**；人为补齐左右数量没有依据。C3 保留为独立问题，当前不实施等点数采样候选。最小新证据是对已有 raw/voxel 点在同一 Gaussian 上的方向贡献与重复性比较，若显示稳定且可恢复的有效约束，再做等预算单变量 align。

## Seed—Match—ESKF 传递与质量信息

69/69 对应 LiDAR atomic 更新均接受，实际 `R_position=diag(.25,.25,.25) m²`，NIS 中位 .060、最大 .273。用 atomic `raw_innovation_xy=z_base−prior_base` 与同 Header Match 重建**真正 LiDAR 更新前的 scan-Header base 位置**；它不同于首次消费 Seed 的状态时刻。atomic 位置增益 X/Y 中位约 .063/.047，Header Joseph 位置修正模长中位 8.13 mm。事件 trace 的 before/after 是 **DelayedReplay frontier** 同时刻状态，而非 scan-Header prior/posterior；其横向修正绝对值中位 6.13 mm，按同 frontier GT 比较的改善中位为 −1.55 mm，不能把它错误标为 scan-time 更新增益。下一捕获帧 Seed 按自身 Header 评价，在两个高速弯窗横向绝对误差中位仍约 .8/1.2 cm；中间还存在 IMU、Kistler、Wheel 和重放，不能将下一帧变化全归给当前 LiDAR。

| 窗（GT 预选） | 速度代表值 | Seed 横向绝对误差中位 | scan-Header LiDAR prior | Match | 更新后位置近似值* |
|---|---:|---:|---:|---:|---:|
| 49 s 高速弯 | 约 36 m/s | 3.5 cm | 2.9 cm | 2.1 cm | 2.4 cm |
| 85.8 s 高速窗 | 约 50 m/s | 3.0 cm | 4.0 cm | 14.2 cm | 5.1 cm |
| 118.6 s 高速弯 | 约 36 m/s | .8 cm | 1.6 cm | 10.6 cm | 2.5 cm |
| 197.7 s 高速弯 | 约 36 m/s | 1.3 cm | 1.9 cm | 9.4 cm | 2.7 cm |

\*位置近似值为 prior base 位置加 Joseph IMU 位置修正，未包含姿态更新引起的杆臂旋转；**不是完整 posterior**。精确同时间 frontier 修正另列于结构化结果。前端并非在所有窗都恶化：49 s 窗 Match 比 prior 更好。总体 69 帧中，按同 Header Seed 比较 54 帧 Match 横向误差较大、15 帧较小；其中 31 帧恶化≥5 cm、3 帧改善≥5 cm。这些相邻帧有关联，仅用于机制定位。E1 源自 SIM-1 的 GT 坐标与共同纵向偏差限制仍在；不据此认定 NDT 的全部横向偏差均为算法错误。

同批正常帧 NDT-OMP fitness 仅 .094–.138 m²，却对应横向误差约 .003–.482 m；fitness 与绝对横向误差 pooled Spearman 约 .39，但七个短窗内方向有正有负。原生 score/source、pair 数、有效覆盖和新增指数权重也未呈跨窗稳定单调关系；NIS 低同样不能证明 Match 更准。这里比较的是**有 GT 的正常精度差异**，不由局部 Hessian/高分判绝对分支，不新增综合质量分数或门控。

## 收口与下一项最小证据

**已停止**：C1 普遍/选择性变薄当前实现、原生 DIRECT26 替换、无选择 DIRECT27 扩邻域、保守硬球门。**保留但未 GO**：基于因果 P 的选择性关联、等预算几何感知采样。当前最值得先确认的是：两个高速弯窗 Match 相对同 Header prior 明显偏移，是否由 source ROI/voxel 表面代表性、地图与 GT 物理参考点、还是 NDT 多 Gaussian 目标的局部偏置产生。最小后续证据应继续用已冻结 69 帧，针对这些窗的 Seed→Match 迭代逐步统计新增/原有关联的轨迹方向梯度与 GT 配对；只在发现可预先定义、能保留可靠约束且不依赖 GT 在线选择的单变量机制时再 align。不能以 69 帧报告 20 Hz 或轨迹 P95；也不能因本轮负结果动 ESKF R/P。
