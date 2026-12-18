# 高速先验地图定位：自适应匹配研究审查与实验设计

FA9地图几何一致性结果见[FA9报告](FA9_MAP_CONSISTENCY_RESULTS.md)；报告、逐帧Map-A/Map-B反事实和哈希归档位于[外置研究目录](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/REPORT.md>)。

日期：2026-12-10。审查基线为本地研究仓库 `39f7d71cf9938e0775e30e512472f6a8a616c648` **加当时未提交工作树**；逐文件 SHA、原始状态和参考版本见 [baseline_manifest.json](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/baseline_manifest.json>)。本轮没有修改生产源码、原始 bag、默认配置或算法，没有构建配准器、启动节点或正式回放。仅下载原论文/官方源码、读历史报告和结构化数据、复算已有 CSV。

## 研究判断

1. **优先验证自适应关联支持尺度，而不是自适应 fitness 门。** KISS 提供的是运动模型偏差对应的点空间距离尺度。它可改变哪些对应进入求解，不能替代绝对位置证据。当前 NDT 的多 Gaussian 概率目标需要重新定义落点，不能复制 ICP 距离到 fitness。
2. **真正未被充分利用的是“哪些数据在约束哪个方向、哪些残差在驱动更新”。** 三 LiDAR 来源/逐点时刻在融合 XYZI 后丢失；OMP 点—Gaussian 支持、空间贡献和优化轨迹未进入 atomic Match；已有点级结构与矩阵信息更多留在历史 CUDA 审计中。先解释输入缺块、关联缺失和异常残差的分别作用，再谈改算法。
3. **局部几何可观测性与绝对分支正确性必须分开。** 历史错误分支可满秩、低 NIS、与 Seed 一致。没有新的绝对证据时继续 UNKNOWN，不能靠扩大统计窗口获得可辨识性。
4. **FAR 完整系统已有项目实测；自适应阈值的单项收益没有被隔离证明。** I10 G2 只调用 FAR registration，距离/核尺度固定；SIM-2 FAR 原生 pipeline 才包含 adaptive handler。两者不能互相补齐证据。
5. **LIO-EKF 更有价值的迁移点是因果预测误差到点空间的传播。** 当前 15D 右误差与它的导航系 Phi-angle 不同；不能拿 posterior P 或 trace(P) 直接放大门限，也不能把使用 prior 的配准 Hessian 逆再作为独立 R。
6. **MAD-ICP 更有价值的是多尺度结构、面厚度权重和信息保留；不是它的 H⁻¹ 自动成为可信 R。** 固定地图允许离线构建这些结构，先做只读几何核验即可判断是否值得开发。

## 本轮新增的最小数据结论

SIM-1 的 SIM-0 OMP 正常基线 profile 共 **4,597** 帧，全部 valid/converged，fitness **0.0806457–1.0482 m²**；`>4` 和 `≥10` 均为 **0**。因此这批输入中，启用正确 backend 标识的 managed 分类只会把 QUALITY_UNAVAILABLE 改成 GOOD，不会新增 fitness 拒绝或触发 degraded R；在 calibrated_fixed、恢复确认数 0、recovery_scale=1、monitor/SIM-8 关闭的对照下，没有必要为这一单点问题启动固定观测 A/B。它不证明别的 normal run、当前新二进制或缺块场景也没有决策差异。[复算结果](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/sim0_managed_opportunity.json>)

同表 align P95/P99/max 为 **26.613/39.518/53.142 ms**，输入约 10 Hz；不能据此签核 20 Hz。Seed Header 有 3,472 帧晚于 scan Header，最近邻绝对时差最大 61.426 ms；这要求将未来的“因果 prior”与现有最近邻 Seed 明确区分，不以事后历史查询重建在线可用证据。

## 交付导航

FA1/FA2 前端专项结果分别见 [FA1资格复审](FA1_FRONTEND_QUALIFICATION.md) 与 [FA2原生NDT支持和连续表面验证](FA2_NDT_SURFACE_RESULTS.md)。FA2 的大型输入、逐帧结果和图表保存在外置研究归档中，不混入生产工程。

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
| [10 E1-R 关联与精度传递](10_E1R_ASSOCIATION_AND_TRANSFER.md) | 69 帧 DIRECT26/真超集 DIRECT27 实际 align、Source 压缩、atomic P/K/R 与前后端精度归因 |
| [11 新方法论文与源码](11_NEW_METHODS_REVIEW.md) | VGICP、概率体素、连续距离场、局部可定位性、连续时间及先验地图紧耦合的原文—官方代码—本工程对照 |
| [12 新方法固定输入实验](12_NEW_METHODS_EXPERIMENTS.md) | 原生 FastVGICP 69 帧配对、T8 连续短窗、UDF 三帧筛选与 89 帧 NDT A0 缺块对照 |
| [13 新方法与融合设计](13_NEW_METHOD_FUSION_DESIGN.md) | 连续 surfel 场 NM1 实测、原生 FastVGICP runner 与 15D 残差级融合时间契约 |
| [14 B2 T8 因果关联](14_B2_T8_CAUSAL_SUPPORT.md) | 消费前 15D P 契约、DIRECT7 选择性外圈支持与 89 帧 A0/B2 实际 align、固定更新融合可行性；附 UDF 与 NDT A0 连续缺块筛选 |
| [15 T8 单帧固定更新](15_T8_SINGLE_UPDATE_EQUIVALENCE.md) | MCAP 实际 scan-Header prior/H/r/R/K/S 的 pose、信息、相关残差单次更新等价，右扰动 reset 和 GT 前后误差 |
| [16 NDT/UDF 缓存与几何融合](16_NDT_UDF_CACHE_MIXTURE_AND_GEOMETRIC_UPDATE.md) | 89 帧缓存 UDF、NU1、连续缺点/地图失配与一次几何级 ESKF 更新 |

## 新方法阶段实测状态（2026-12-11）

T8 retry1 的配准后 MCAP diagnostic 含 frame 1055 实际 scan-Header 更新先验 P/H/r/R/K/S，已在 [15 单帧固定更新](15_T8_SINGLE_UPDATE_EQUIVALENCE.md) 验证现有同一 6D 位姿因子的三种代数表达、右扰动 reset 和 GT 前后误差。它只供离线后端复核，不能作为 B2 前端消费时的 scan-time P，且未建立新点级因子或融合收益。

最新 B2 结果见 [14 T8 因果关联](14_B2_T8_CAUSAL_SUPPORT.md)，原有固定输入实验见 [12](12_NEW_METHODS_EXPERIMENTS.md)，论文/源码审查见 [11](11_NEW_METHODS_REVIEW.md)，15D 残差融合与时间契约见 [13](13_NEW_METHOD_FUSION_DESIGN.md)。原生 FastVGICP 在 69 个 E1 冻结帧上横向绝对误差中位改善 2.53 cm，但 yaw 误差中位变差 0.0136°、16/69 未达到停止条件、frontend P95 113 ms，当前配置未晋级；NM1 surfel 连续场特定实现也 NO-GO。T8 的 89 帧 SIM-0 NDT 短窗采集有效，消费前同状态完整 15×15 P 可用。研究专用 B2 在其上恢复 5,112 个原 DIRECT7 无支持点，实际 A0/B2 配准的横向配对改善中位仅 5.12 mm、无一帧达到 5 cm 辨识门，**此具体 3σ 选择性扩圈机制 NO-GO 晋级**。Seed Header 到 scan Header 仍差 0.004–0.830 ms，精确 scan-time prior 需要另行传播；不可把共享 P 当逐点独立噪声。T8 同输入 FastVGICP/NM1 尚未运行，单帧扰动结果只作机制敏感性。新增三帧 unsigned nearest-point UDF 正常配准筛选：合成平面/角点梯度检查通过，A0−UDF 横向误差改善 2.83/5.86/0.63 cm，但每帧 5.91–12.35 s 建场，未扩大至全窗且没有 UDF 缺块证据。另完成 T8 连续 89 帧 NDT A0 的 random50、左右半空间、前向 ±30° 缺块及组合缺块+固定 Seed 偏移；全部条件 89/89 收敛，横向配对中位改变量 −0.08 至 −1.95 cm，只能视为同一弯道敏感性证据。UDF 明确是局部 unsigned 点集距离格，不是 signed TDF。完整散列 manifest：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_t8_udf_u1_2026-12-11/t8_udf_mask_experiment_manifest.json`。当前没有候选进入 E1b、固定观测融合或 ESKF 闭环。

历史阶段设计仍保留供追溯；实际执行状态以 12 为准。

## 历史 E0 阶段的首项实验计划（已完成）

以下内容是 E0 启动时的计划记录，不是当前待办；执行结果见 [08 E0/E1a 实测](08_E0_E1A_RESULTS.md)，最新路线以本页“新方法阶段实测状态”和 [12 新方法固定输入实验](12_NEW_METHODS_EXPERIMENTS.md) 为准。

**E0：固定 Scan/ROI/Seed 的“残差—支持—影响”诊断与受控缺块反事实。** 使用已有 I10-P5/S1 冻结输入，保持位姿固定，分别做等数量随机删点、整方位缺块和地图局部失配，统计 PCL residual、NDT 真实关联支持及被移除数据的梯度/方向贡献；先不改匹配和后端。并对已有连续 Seed/Match 只做 KISS 尺度 shadow 更新，展示错误历史污染及门限是否实际改变关联支持。目的不是重复评测 fitness，而是回答“自适应关联究竟能移除有害贡献，还是只删掉弱约束”。

现有冻结输入来自实车、无独立 GT，只能给机制结论；SIM-0 尚缺同 Header 的精确 Deskew/ROI 快照。E0 若未发现足够的可改变关联支持或有害贡献分离，**停止自适应门路线**；若有，再做带 GT 的最小候选固定输入实验。无需先重跑 Loop7、重开 anchor 或重选完整配准器。

复算脚本：[summarize_existing_profile.py](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/summarize_existing_profile.py>)；第二次独立执行与首份摘要共有字段完全一致。原论文公式页已用Poppler渲染并核对。

后续 E0 已实测并完成 A0 两次配准及完整迭代支持检查，见 [08 E0/E1a 实测结果](08_E0_E1A_RESULTS.md)。本报告其余章节保留为前阶段设计和方法审查；候选 A1/A2 尚未获得准入。

E1 已完成 69 帧同 Header GT 冻结输入和 C-only 受控法向变薄实际 align，结果为该具体候选 **NO-GO**；B 获得同次回放 Seed/P 和扩大支持的 shadow，但严格 scan-time 因果契约及 B-only 精度仍不足。以 [09 E1 实测](09_E1_GEOMETRY_AND_PRIOR_RESULTS.md) 为当前入口，不再把本页的 E0 计划当作未执行任务。

E1-R 已在同一冻结数据上验证原生 DIRECT26 和真正包含中心格的 DIRECT27：更多 Gaussian 关联未改善正常高速弯精度，直接扩大搜索 **NO-GO**。同 Header atomic 更新表明多个高速弯窗的 Match 明显劣于更新前 prior，而当前 ESKF 小增益抑制了误差传播；随机 5000 点封顶不作用于这些高速弯窗。当前结论与证据入口改为 [10 E1-R 实测](10_E1R_ASSOCIATION_AND_TRANSFER.md)。


2026-12-11 bounded follow-up added to [12](12_NEW_METHODS_EXPERIMENTS.md) and [14](14_B2_T8_CAUSAL_SUPPORT.md): a three-frame E1 FastVGICP covariance-source comparison passed finite-raw-to-frozen-centroid one-to-one qualification but the raw-moment arm converged 2/3 and added front-end work; a separate three-sentinel T8 UDF screen reused one in-memory field per frame across normal/random50/forward-gap inputs (random50 converged 2/3). These are screening results, not robust candidate qualification. External evidence: `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_cov_source_2026-12-11/REPORT.md` and `phase_adaptive_ndt_t8_udf_u1_2026-12-11/udf/t8_udf_mask_screen.json`.

### 2026-12-11 阶段更新：缓存 UDF、世界失配反事实、几何因子

固定地图 UDF 场已按冻结 T8 局部地图 hash 离线缓存，完成正常、5/10/20% 连续输入随机删点及三类固定世界面板失配的 89 帧对照。正常短窗 UDF 成功 70/89、成功子集横向误差中位 4.17 cm，较 NDT 同帧成功输出显示筛选信号；但只有单弯证据，当前仅支持进入独立弯连续 GT 验证。缓存占 550.7 MB，align P95 38.9 ms；缓存域依赖冻结 Seed 覆盖，不是全图通用缓存。当前 NU1 warm-start 特定形式 NO-GO；三种面板条件下 NDT 均 89/89 收敛，反事实没有证明 NDT 必然受损。UDF 点级 ESKF 更新在一个实际 scan-Header prior/P 上采用未标定分块独立噪声，横向变好但纵向与 yaw 变差，故不进入闭环。详见 [16 实测报告](16_NDT_UDF_CACHE_MIXTURE_AND_GEOMETRIC_UPDATE.md)。

### Phase NM3: continuous probability field and geometric ESKF (2026-12-11; updated 2026-12-12)

PF1b remains NO-GO. PF2's 27-cell result is a 27.47% relative density underestimate at one query, not global integrated probability mass loss; its sentinel align reached a translation bound. PF3 exact full-mixture align completed 16 frames, but only one frame improved laterally by at least 5 cm, without independent-window replication, and runtime was 14.44/71.78/78.45 s (median/P95/max), so this CPU implementation is closed. F0/F1 then advanced to a 79-frame offline update comparison: the tested pose-R, residual MAP, and iterated native-score MAP did not improve held-out position accuracy; no candidate enters closed loop. The scan-Header prior/P remains offline backend evidence, not a causal frontend prior. The detailed [NM3 supplement](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/NM3_SUPPLEMENT_20261212.md>) supersedes the earlier status.


### 2026-12-12 NM3 有限补充与 F0/F1 实测

补充实验修正了 NM3 证据边界：PF2 27-cell 数字是特定查询位置密度低估27.47%，不是全空间积分质量损失；PF1b 体素中心锚点会使偏心 Gaussian 的目标极值偏移。PF2 sentinel 错误触及平移边界；PF3 精确全图 mixture 完成16帧，但仅一帧达到5 cm横向改善且无独立窗复现，运行中位/P95/max为14.44/71.78/78.45 s，故关闭该 CPU 实现。F0/F1 已在79帧做隔离标定和实际更新对照：当前独立 pose-R、几何残差 MAP、迭代 NDT-score MAP均未改善留出位置精度；不进入闭环。scan-Header prior/P 是离线后端证据，不是前端因果 prior。详见 [12月12日补充报告](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11/NM3_SUPPLEMENT_20261212.md>)。

### Phase NM4：独立前端精度与系统基线（2026-12-11）

[18 NM4 实测](18_NM4_FRONTEND_SYSTEM_RESULTS.md)复用 E1、T8 和 SIM-1 归档：T8 缓存 UDF 的19个失败均为60次迭代上限；独立49/118.6/197.7 s高速弯分别成功7/9/8帧，成功交集横向配对改善中位−2.42/+1.10/−0.23 cm，T8的单弯收益未复现，当前实现NO-GO。85.8 s高速直道有+9.61 cm横向信号，但不是高速弯准入。SIM-1完整双臂系统基线已存在，ESKF与生产EKF的全程XY RMSE为0.321/0.693 m；不重复回放，SIM-8B正常闭环与实车默认配置验收仍缺。36对短时相邻扫描中，受限二维scan-to-scan ICP未改善已有Kistler+Bosch相对预测，暂不进入多帧融合。结构化结果在外置卷 `phase_nm4_frontend_system_2026-12-11/`。

## Phase NM5：高速运动与地图目标偏移（2026-12-11）

[19 NM5 实测](19_NM5_ACCURACY_BIAS_RESULTS.md)复用 SIM-0 与 E1/NM3 冻结数据：Kistler+Bosch 92 个起点的 0.1–10 s 相对预测、8 帧原生一致性 NDT 目标剖面已完成。短时仿真预测极准，10 s 高速弯误差明显累积；八帧 GT 横向切片的得分偏移与 Match 误差同向，固定关联后仍存在，但尚不能唯一归因于地图、Deskew 或参考点。无可辨识单变量前端候选，本轮不强行改目标；严格 ESKF 无更新传播及 20 Hz 实车仍缺证据。结构化结果在外置卷 `phase_nm5_accuracy_bias_2026-12-11/`。

### Phase NM6：输入链反事实（2026-12-11）

[20 NM6 实测](20_NM6_INPUT_CHAIN_RESULTS.md)从既有 fused MCAP 在四个独立高速/直道短窗导出40帧，并用原生NDT-OMP对0.8/0.4/0.2 m及原始CropBox Source实际配准。0.2 m横向中位误差下降，但逐帧均未达到5 cm辨识门；原始全点XY/Yaw回退且计算长尾超过100 ms。无可靠逐点时间使GT Oracle Deskew不适用，独立仿真静态地图缺失。原生ESKF删减事件分支已运行，但重建全更新分支与归档轨迹相差至约17.5 cm，系统级精确分支归因仍未取得资格。


## Phase NM7：ESKF 运动预测与速度信息（2026-12-11—12）

[21 NM7 实测](21_NM7_MOTION_RESULTS.md)扩展 0.2 m Source 对照至 69 帧：五个弯窗有约 0.94–2.57 cm 的配对横向改善中位，静止与高速直道回退，连续 20 Hz 收益仍未验证。相同初态研究分支中，Kistler 速度残差很小但长时位置漂移伴随 Yaw 误差；五窗 Kistler 更新姿态/陀螺偏置增益置零后 XY 终点误差下降，一窗 Yaw 退步。完整重放控制臂仍与归档轨迹有 8–15 cm 窗口中位差，不能据此主张闭环收益。

## Phase NM8：原生重放资格与 Kistler 耦合（2026-12-12）

[22 NM8 结果](22_NM8_KISTLER_COUPLING_RESULTS.md)更新本阶段实测状态。`states.csv` 的 ros_now 与状态 Header 偏差 p50/p95/p99 为 3.905/3.945/4.038 ms；旧 runner 时间标签反事实令 85.8 s 窗 10 s 末位置变化 6.8–12.2 cm，但独立 rosbag 回放的事件顺序也不同，故不能唯一解释旧 8–15 cm 差值。新建原生 N0/S0 同步控制臂 Gate 1 通过：381,562 项逐事件零差异。Kistler 15 维 Jacobian 最大有限差分误差 `7.25e-8`。K1/K2/K3 五个旧窗固定 LiDAR 结果变化小且混合，未获独立正常精度/预测准入；K3 全程无 LiDAR 压力运行严重发散。生产 5000 点封顶的 0.2 m Source 69 帧筛选显示约 0.82 cm 横向中位改善，但未达连续窗口准入。短 outage/recovery、独立多时长运动和真实 Seed 闭环未运行。详见 [22 NM8 实测报告](22_NM8_KISTLER_COUPLING_RESULTS.md)。机器可读结果在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/`。

## Phase FA1：NDT/VGICP 与连续表面资格复审（2026-12-12）

FA1 独立于 NM8，研究源码位于 `research/adaptive_ndt_20261210/fa1/`，阶段报告见 [FA1_FRONTEND_QUALIFICATION.md](FA1_FRONTEND_QUALIFICATION.md)，结构化结果在外置目录 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/`。实际历史 UDF 的平面极值偏移与 E1/T8 网格相位敏感性已验证；FastVGICP 未收敛帧均位于64次外层预算边界，但旧 stderr 不足以区分最后LM步失败和delta门未满足。新 bounded Gaussian patch 候选通过所测合成几何后，在预选四帧 E1 上未形成稳定收益，因此没有扩大为全窗实验、NDT分数融合、CUDA或ESKF质量输入。地图散布、测量噪声、目标曲率与位姿估计协方差仍严格区分；本轮没有产生已标定协方差。完整Gate及未执行阶段见阶段报告。


## Phase FA3：NDT 表面几何配准与优化资格验证（2026-12-14）

[FA3 实测报告](FA3_NDT_SURFACE_RESULTS.md)在新分支复核了FA2七帧的原生NDT基线、Python DIRECT7 score adapter、信赖域优化器、H1完整`s·G`目标及H2 Gaussian支持下的局部平面目标。原生NDT基线七帧精确重放；研究求解器在动态DIRECT7边界七帧均未达到资格收敛，因此H1-T/N2端点不作精度结论。H1完整乘积存在离面极值反例；H2候选真实外层更新被保守支持约束全部拒绝。原生NDT删块影响分析形成方向敏感性代理，但未获协方差标定资格。七帧门未通过，因此全E1/T8、独立留出弯、缺失数据及工程化阶段NOT_RUN。外置结构化结果 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/`；研究源码 `research/adaptive_ndt_20261210/fa3/`。
# FA4后续结果

FA4 修正并复核了 NDT 支持下的局部表面配准：FA3 H2 的无穷支持硬门会拒绝正常 NDT/GT 终点；移除后仍未达到七帧合法收敛门，因此未进入完整序列。详见[FA4资格结果](FA4_NDT_SURFACE_QUALIFICATION.md)及其外置结构化证据。

## Phase FA5：连续几何场与稀疏降级（2026-12-14）

[FA5 结果](FA5_CONTINUOUS_GEOMETRY_RESULTS.md)基于 FA4 独立分支，在相同七帧冻结输入上检验了普通点面、归一化连续表面、Gaussian 引导及真实地图点降级。合成数学门通过，但七帧机制门无候选通过；原始高密度同图消融只做两帧机制诊断。外置完整逐帧数据和 SHA256 在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/`，研究源码在 `research/adaptive_ndt_20261210/fa5/`。未进入 E1/T8 全序列、独立高速弯、CUDA 或 ESKF。

## Phase FA6：连续几何场结构与实际精度验证（2026-12-15）

[FA6 结果](FA6_GEOMETRIC_FIELD_RESULTS.md)复核 FA5 结构传递合并、几何资格与优化数值敏感性。G1-B 在双层桥接合成例中移除了中间虚假低谷，但对 E1 全部 69 帧的诊断扩筛未显示高速弯横向收益可复现；直道和静止改善伴随多个弯窗回退。原始同源高密度地图扩大结构覆盖，七帧精度结果混合。未进入 T8 全序列、独立弯、缺失数据、CUDA 或 ESKF。完整结构化记录位于外置归档 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/`，代码位于 `research/adaptive_ndt_20261210/fa6/`。

## Phase FA6-R：评价资格与跨方法误差归因（2026-12-15）

[FA6-R 报告](FA6R_FRONTEND_AUDIT.md)基于 FA6 的独立分支，并纳入用户提交 `14f50b1` 的方向诊断和稀疏回退修复。修复后重算69帧终点，G0支持计数修正6帧，但位姿、G1-B精度及工程资格不变。原生NDT冻结输入重放两次逐帧一致；Same-event raw innovation 支持 XY-only Prior 代理核验，完整Prior姿态仍缺失。85.8 s直道相对NDT的约10 cm横向收益只是回到Seed/Prior附近；三个高速弯未见G1-B一致收益。现有证据未形成非GT在线可识别的互补机制，所以联合目标、T8完整扩展及独立弯验证均未运行。完整逐帧结果、summary、图表和SHA256在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/`。

## FA7

See [FA7 spatial bias, complementarity and motion model results](FA7_SPATIAL_BIAS_RESULTS.md).

## FA7-R

See [FA7-R results](FA7R_RESULTS.md).

## FA8-R

See [FA8-R dynamic velocity ablation and static LiDAR attribution](FA8R_RESULTS.md).

## FA10

See [FA10 map consistency and first-LiDAR/backend attribution](FA10_MAP_BACKEND_RESULTS.md) and the external archive `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa10_map_error_decomposition_2026-12-16/`.

## FA11

See [FA11 Map-B to ESKF transfer results](FA11_MAPB_ESKF_TRANSFER.md) and the full external archive `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/`. FA11 performed one native continuous same-process primary/shadow replay with 785 paired Map-A/Map-B pose substitutions. ESKF XY RMSE improved 20.88 cm on the common Estimate Header grid and high-speed-bend lateral P95 improved 19.12 cm. This validates fixed-observation transfer only; closed-loop map-dependent Seed feedback, an independent physical map, and production qualification remain outstanding.

## FA12

See [FA12 Map-B closed-loop results](FA12_MAPB_CLOSED_LOOP_RESULTS.md). One actual Map-A and one Map-B causal NDT→ESKF→Seed replay completed with the qualified short-window runner; both are diagnostics, not repeatability-qualified. Map-B reduced closed-loop lateral error quantiles but did not retain the FA11 fixed-observation XY result: the current single-run sample shows larger XY RMSE, longitudinal error and yaw error. Real-time NDT outputs have no exact Header overlap with FA11’s 785 frozen pose pairs, and the state trace has no exact inter-arm Estimate Header overlap, so the system-level attribution remains insufficient. External data and figures are under `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12_mapb_closed_loop_2026-12-16/`.
