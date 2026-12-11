# NM3 有限补充与几何级 ESKF 转向（2026-12-12）

## 结论

PF1b 仍为 **NO-GO**。补充的偏心 Gaussian 证实 Wendland 权重锚在体素中心会额外推动 score 极值：Gaussian 均值偏离中心 0.42 m 时，合成 score 极值距中心 0.1214 m，反向偏离均值 0.2986 m。平面跨 1.5 m cell 界面的该合成例 value/gradient 跳变量分别约 `2.98e-6` / `4.52e-6`；这验证了采样点横跨格界时当前 DIRECT7 邻域仍连续，但不消除偏心 Gaussian 的目标偏置。此前 Gate1 合成 Gaussian 全部以体素中心为均值，未覆盖此机制；这修正证据边界，不重开 PF1b。

PF2 的 27-cell 截断数字应精确表述为：在特定查询 `x=[1.5−1e-6,0.3,0.2]`，局部截断密度仅为全图精确 mixture 密度的 `0.72529`，即该点相对密度低估 27.47%；它不是全空间积分丢失 27.47% 概率质量。局部截断的 NLL 与梯度仍分别偏差 `0.3212` 和 `0.4121`，所以这个查询近似仍不合格。

## PF2/PF3 实际配准

`nm3_field.py::Field.mix` 对没有任何局部 Gaussian 支持的截断查询已改为返回 `+inf` NLL、零梯度和有限 Hessian，不再产生 NaN。完整 pose 的有限差分通过：PF2、PF3 最大梯度绝对误差分别 `2.94e-9` / `2.94e-9`；native DIRECT7 score 与右扰动位姿 Jacobian 最大误差 `1.10e-9`。PF3 的有限均匀异常点域在内部、边界及外部查询均产生有限值/梯度/Hessian；异常点均匀密度只定义在预注册有限 ROI 扩张域，边界存在其预期的密度跳变。资格细节见 `fusion/nm3_supplement.json`。

PF2 三哨兵中，frame 1055 虽然 SciPy 以目标相对下降停止，但平移增量 `y` 达到 +2 m 物理边界，最终 XY 误差约 2.45 m。该错误收敛足以拒绝 PF2 的本轮实现，未运行 16 帧扩展。

PF3 通过三哨兵后，在原预登记 16 帧同 Source/ROI/Seed/GT 上完成全图精确 Gaussian mixture + `epsilon=0.05` 有限 ROI 均匀异常混合。16/16 解有限、有界，全部因相对目标下降停止，没有线搜索异常或迭代上限；相对目标停止不等同于物理梯度已达到独立设定的驻点阈值。相对原生 NDT：横向绝对误差改善中位 `1.05 cm`，只有 1 帧达到 5 cm 改善，且没有跨独立窗复现；XY 改善中位 `0.97 cm`，Yaw 绝对误差改善中位约 `0.00042°`。运行时间中位/P95/max 为 `14.44/71.78/78.45 s`，远超实时预算。**结论：该精确 PF3 前端不继续；PF2 此具体组合停止。** 逐帧配对见 `results/mixture_stage2b_gt_paired.json`，结构化摘要见 `results/mixture_stage2b_summary.json`。这不否定所有连续概率场。

## F0/F1 多帧实际验证

从现存 E1 与 T8 MCAP 按严格相同 scan Header 恢复完整 `15×15 prior P` 和独立 LiDAR event：E1 `69/69`、T8 `89/89` 精确 join。被选择的 79 帧（E1 69 + T8 10）用于此轮，E1 有 37 帧 Seed Header 晚于 Scan；其 prior 仍是配准后、当前 LiDAR 更新前的 **离线后端** prior，不能称为前端在线因果 prior。GT 精确插值到 Scan Header；T8 单个弯窗只作 holdout。

F0 用 frozen Source、ROI、Gaussian 重建 DIRECT7 邻域关系，并导出 79 帧共 `1,531,253` 个 pair 的 Source index、Gaussian key、残差、Mahalanobis `q`、原始指数权重、每点归一化 pair 权重与 5 m 世界空间 block ID：`fusion/F0_F1_regenerated_DIRECT7_associations.npz`。这是当前规则下重新计算的关联；历史快照没有 per-return association identity，因此不能称作原运行逐点关联复现。

E1 windows 0/2/4 的 30 帧只用于训练，windows 1/3/5/6 的 39 帧留出验证；独立训练窗口的 weighted residual 均值差异明显（各窗 map-frame bias 约 `[0.156,-0.015,0.153]`、`[0.123,0.005,0.117]`、`[0.017,-0.054,0.041]` m），验证窗合并均值约 `[0.033,-0.019,0.018]` m；T8 holdout 又约 `[-0.042,-0.091,0.158]` m。训练偏差不可稳定迁移。校准集 bias-corrected Mahalanobis 方差比例 `alpha=2.164`，三个训练窗均值 q 为 `6.24/6.90/6.69`。这些量目前只作为独立标定尺度，尚未建模空间相关，也不具统计一致性声明。中位 6D 几何信息谱约 `[4.41e3,5.13e3,6.21e3,2.27e6,1.65e7,2.05e7]`，方向信息高度不均衡。

F1 比较同一 prior/GT 下的原生固定 R 位姿更新、训练窗标定 pose-R、bias/alpha/训练信息尺度标定的残差线性 MAP，以及直接 native DIRECT7 score + prior 的迭代 MAP。E1 留出 39 帧的绝对误差中位数（prior → 原生固定 R → 标定 pose-R → 残差 MAP → 迭代 native-score MAP）：

| 指标 | Prior | 固定 R | 标定 pose R | 几何残差 MAP | 迭代 NDT-score MAP |
|---|---:|---:|---:|---:|---:|
| 横向 | 6.01 cm | 5.63 cm | 10.73 cm | 8.06 cm | 6.39 cm |
| 纵向 | 6.84 cm | 6.35 cm | 7.34 cm | 9.72 cm | 5.95 cm |
| XY | 12.22 cm | 12.65 cm | 21.68 cm | 19.64 cm | 14.93 cm |
| Yaw | 0.0651° | 0.0642° | 0.0247° | 0.0328° | 0.0391° |

训练集上两个数据驱动候选看似更好，但独立验证出现位置误差交换/回退。迭代 NDT-score MAP 的训练标定会把 prior 使用一次并直接使用实际 NDT score；在 E1 留出它的横向误差仍从 6.01 增至 6.39 cm、XY 从 12.22 增至 14.93 cm，T8 holdout 横向从 8.86 增至 10.00 cm、XY 从 42.74 增至 42.79 cm。79 帧优化中 42 次线搜索异常，37 次因相对目标下降停止；运行中位/P95/max `1.22/2.61/3.27 s`。**几何级候选不进入闭环。** 原生固定 R 在 E1 留出仅有毫米级变化，不足以支持调默认 R。

完整 79 帧结果、每帧方法配对、event IDs、状态 P 和重建关联统计见 `fusion/F0_F1_geometry_calibrated_eval.json`。现有 prior/P 只支持离线 single-update replay；GT 只用于训练分窗校准和隔离验证，不进入配准。空间块相关仍未校准，不能把当前误差改善称作统计一致性。

## 决策

1. PF1b 维持 NO-GO；具体原因补充为中心锚点会对偏心 Gaussian 引入额外目标梯度。
2. PF2 该精确全图 mixture 在 Sentinel 1055 错误收敛，停止；PF2/PF3 局部近似不再开发。
3. PF3 16 帧没有可跨窗复现的辨识精度收益，且 CPU 秒级，关闭本实现。
4. 几何残差和独立 pose-R 在训练/验证窗迁移失败；迭代 NDT-score MAP 验证位置精度回退且有大量线搜索异常，当前 F1 不进闭环。此为当前关联/噪声/场景证据下的候选 NO-GO，不否定其他校准式几何融合。
5. 下一阶段只在独立新问题下决定是否再采集：若推进几何融合，必须先建立跨场景稳定的残差偏差/空间相关噪声标定和冻结关联策略；若无此依据，不增加经验尺度调参。

所有输入复用现有冻结采集和 MCAP，无完整 bag 重放；生产源码、默认配置与原始 bag 未改。代码修正仅限研究 overlay `research/adaptive_ndt_20261210/nm3/nm3_field.py`，大体积结果和新脚本均在外置卷。
