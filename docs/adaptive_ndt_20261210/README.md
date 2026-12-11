# 高速先验地图定位：自适应匹配研究审查与实验设计

日期：2026-12-10。审查基线为本地研究仓库 `39f7d71cf9938e0775e30e512472f6a8a616c648` **加当时未提交工作树**；逐文件 SHA、原始状态和参考版本见 [baseline_manifest.json](</media/ltc/新加卷/autoeagle/phase_adaptive_ndt_2026-12-10/baseline_manifest.json>)。本轮没有修改生产源码、原始 bag、默认配置或算法，没有构建配准器、启动节点或正式回放。仅下载原论文/官方源码、读历史报告和结构化数据、复算已有 CSV。

## 研究判断

1. **优先验证自适应关联支持尺度，而不是自适应 fitness 门。** KISS 提供的是运动模型偏差对应的点空间距离尺度。它可改变哪些对应进入求解，不能替代绝对位置证据。当前 NDT 的多 Gaussian 概率目标需要重新定义落点，不能复制 ICP 距离到 fitness。
2. **真正未被充分利用的是“哪些数据在约束哪个方向、哪些残差在驱动更新”。** 三 LiDAR 来源/逐点时刻在融合 XYZI 后丢失；OMP 点—Gaussian 支持、空间贡献和优化轨迹未进入 atomic Match；已有点级结构与矩阵信息更多留在历史 CUDA 审计中。先解释输入缺块、关联缺失和异常残差的分别作用，再谈改算法。
3. **局部几何可观测性与绝对分支正确性必须分开。** 历史错误分支可满秩、低 NIS、与 Seed 一致。没有新的绝对证据时继续 UNKNOWN，不能靠扩大统计窗口获得可辨识性。
4. **FAR 完整系统已有项目实测；自适应阈值的单项收益没有被隔离证明。** I10 G2 只调用 FAR registration，距离/核尺度固定；SIM-2 FAR 原生 pipeline 才包含 adaptive handler。两者不能互相补齐证据。
5. **LIO-EKF 更有价值的迁移点是因果预测误差到点空间的传播。** 当前 15D 右误差与它的导航系 Phi-angle 不同；不能拿 posterior P 或 trace(P) 直接放大门限，也不能把使用 prior 的配准 Hessian 逆再作为独立 R。
6. **MAD-ICP 更有价值的是多尺度结构、面厚度权重和信息保留；不是它的 H⁻¹ 自动成为可信 R。** 固定地图允许离线构建这些结构，先做只读几何核验即可判断是否值得开发。

## 本轮新增的最小数据结论

SIM-1 的 SIM-0 OMP 正常基线 profile 共 **4,597** 帧，全部 valid/converged，fitness **0.0806457–1.0482 m²**；`>4` 和 `≥10` 均为 **0**。因此这批输入中，启用正确 backend 标识的 managed 分类只会把 QUALITY_UNAVAILABLE 改成 GOOD，不会新增 fitness 拒绝或触发 degraded R；在 calibrated_fixed、恢复确认数 0、recovery_scale=1、monitor/SIM-8 关闭的对照下，没有必要为这一单点问题启动固定观测 A/B。它不证明别的 normal run、当前新二进制或缺块场景也没有决策差异。[复算结果](</media/ltc/新加卷/autoeagle/phase_adaptive_ndt_2026-12-10/sim0_managed_opportunity.json>)

同表 align P95/P99/max 为 **26.613/39.518/53.142 ms**，输入约 10 Hz；不能据此签核 20 Hz。Seed Header 有 3,472 帧晚于 scan Header，最近邻绝对时差最大 61.426 ms；这要求将未来的“因果 prior”与现有最近邻 Seed 明确区分，不以事后历史查询重建在线可用证据。

## 交付导航

| 报告 | 对应交付 |
|---|---|
| [01 当前代码与数据链](01_BASELINE_DATA_CHAIN.md) | 最新本地基线、生产/研究/运行配置、完整接口与时间语义 |
| [02 历史继承矩阵](02_EVIDENCE_INHERITANCE.md) | 有效、有效失败、证据不足、尚未研究及旧 G2 命名区分 |
| [03 四方法源码审查](03_REFERENCE_METHODS.md) | KISS、FAR、LIO-EKF、MAD 的公式、源码、论文差异与局限 |
| [04 fitness 与信息压缩](04_FITNESS_INFORMATION.md) | 数学语义、缺块分解、跨后端可比性与信息成本 |
| [05 适配性与候选排序](05_CANDIDATE_ROUTES.md) | 七个迁移落点、污染边界、候选数学与成本 |
| [06 最小实验与验收](06_FALSIFIABLE_EXPERIMENTS.md) | 第一项实验、前置证据、单变量对照、停止条件与闭环准入 |
| [07 可点击源码定位表](07_SOURCE_LOCATIONS.md) | 本次已核对的具体文件/函数/行号 |
| [08 E0/E1a 实测](08_E0_E1A_RESULTS.md) | 六帧原生 probe、正常几何与缺块、A/B/C 证据和准入结论 |
| [09 E1 同帧 GT 实测](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md) | 一次统一回放、原始地图几何、C-only 实际 align、同状态 P 与 B 关联 shadow |

## 最值得接着实际做的第一项实验

**E0：固定 Scan/ROI/Seed 的“残差—支持—影响”诊断与受控缺块反事实。** 使用已有 I10-P5/S1 冻结输入，保持位姿固定，分别做等数量随机删点、整方位缺块和地图局部失配，统计 PCL residual、NDT 真实关联支持及被移除数据的梯度/方向贡献；先不改匹配和后端。并对已有连续 Seed/Match 只做 KISS 尺度 shadow 更新，展示错误历史污染及门限是否实际改变关联支持。目的不是重复评测 fitness，而是回答“自适应关联究竟能移除有害贡献，还是只删掉弱约束”。

现有冻结输入来自实车、无独立 GT，只能给机制结论；SIM-0 尚缺同 Header 的精确 Deskew/ROI 快照。E0 若未发现足够的可改变关联支持或有害贡献分离，**停止自适应门路线**；若有，再做带 GT 的最小候选固定输入实验。无需先重跑 Loop7、重开 anchor 或重选完整配准器。

复算脚本：[summarize_existing_profile.py](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/summarize_existing_profile.py>)；第二次独立执行与首份摘要共有字段完全一致。原论文公式页已用Poppler渲染并核对。

后续 E0 已实测并完成 A0 两次配准及完整迭代支持检查，见 [08 E0/E1a 实测结果](08_E0_E1A_RESULTS.md)。本报告其余章节保留为前阶段设计和方法审查；候选 A1/A2 尚未获得准入。

E1 已完成 69 帧同 Header GT 冻结输入和 C-only 受控法向变薄实际 align，结果为该具体候选 **NO-GO**；B 获得同次回放 Seed/P 和扩大支持的 shadow，但严格 scan-time 因果契约及 B-only 精度仍不足。以 [09 E1 实测](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md) 为当前入口，不再把本页的 E0 计划当作未执行任务。


### 2026-12-12 NM3 有限补充与 F0/F1 实测

PF1b 的体素中心锚定在偏心 Gaussian 上引入极值偏移，维持 NO-GO。PF2 的27.47%是指定查询点的相对密度低估；PF2 sentinel 错误触及平移边界。PF3 精确全图 mixture 已完成16帧实际配准，缺少跨窗精度收益且CPU耗时秒级，关闭当前实现。几何级 F0/F1 已做79帧离线更新对照，当前标定及 MAP 候选未改善留出位置精度，不进入闭环。详见 [17 NM3 有限补充实测](17_NM3_FINITE_SUPPLEMENT.md)。


### Phase NM4：独立前端精度与系统基线（2026-12-11）

[18 NM4 实测](18_NM4_FRONTEND_SYSTEM_RESULTS.md)复用 E1、T8 和 SIM-1 归档：T8 缓存 UDF 的19个失败均为60次迭代上限；独立49/118.6/197.7 s高速弯分别成功7/9/8帧，成功交集横向配对改善中位−2.42/+1.10/−0.23 cm，T8的单弯收益未复现，当前实现NO-GO。85.8 s高速直道有+9.61 cm横向信号，但不是高速弯准入。SIM-1完整双臂系统基线已存在，ESKF与生产EKF的全程XY RMSE为0.321/0.693 m；不重复回放，SIM-8B正常闭环与实车默认配置验收仍缺。36对短时相邻扫描中，受限二维scan-to-scan ICP未改善已有Kistler+Bosch相对预测，暂不进入多帧融合。结构化结果在外置卷 `phase_nm4_frontend_system_2026-12-11/`。
