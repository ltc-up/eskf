# Adaptive-NDT E0 实测与 E1a 准入（2026-12-10）

## 结论和证据等级

本轮完成了六个 I10-P5/S1 固定 Scan/ROI/真实 ESKF Seed 的 OMP 固定姿态诊断、等点数随机/方位删点、左右单侧删点、一帧地图块移除、KISS 原式正常历史 shadow、B 的点空间 Jacobian 数值验证与历史 P shadow，以及六帧 A0 原始 OMP 的两次 align 和完整迭代路径支持检查。输入是实车、**没有独立 GT**；下面所有实车数值仅证明机制，不能排序绝对精度。没有运行 E1a 候选 A1/A2：当前有数学定义的保守 Gaussian 支持门在六帧的 6 m 和 2.337 m 尺度下，**所有实际迭代位姿均为零动作**；0.9 m 的窄门仅删除极低 score 权重的少数 pair，也没有带 GT 的正确/错误对应证据。不存在符合本阶段准入的前端候选，强做 A1/A2 只会把零动作或潜在删约束误写成精度改进。

结构化证据：[E0 资格和逐帧摘要](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/e0_verification.json>)、[58 行固定姿态结果](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/e0_results.csv>)、[A0 两次 align](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/e1a_a0_repeat.csv>)。独立工具为 [e0_probe.cpp](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e0_probe.cpp>)，参数固定为 CropBox x±100/y±35/z[1,15]、VoxelGrid .8 m、mt19937(42) 随机保留最多 5000、OMP DIRECT7/resolution1.5/step .2/epsilon .01/max35/线程1；target 是每帧冻结 ROI。随机删点固定种子 741923，保留 floor(N/2)；方位缺块预设中心为车体右侧 −90°，按角距离删至与随机臂**相同点数**。左右臂按源点 y 的正负拆分；23166 的左侧为空，单侧统计记缺测。历史 Match 姿态来自 CUDA，只作为 evaluation T，不是 OMP/GT 真值。

## 工具资格

六帧重建 source 点数 2024/2155/970/2481/1767/2084、ROI 点数均与归档 H1 运行 profile 相同；58 行满足本 probe 的计数和公式检查。历史回放未保存 post-preprocess PCD 的逐点哈希，故**跨运行逐点同一性仍未直接验证**，本资格只证明冻结原始 Scan/ROI、相同公开预处理步骤和当前原生 OMP 的一致性。native `computeDerivatives` score 与使用同一 PCL transformed cloud 的逐 pair float 公式重构最大相对差 **7.25×10⁻⁸**，优于 10⁻⁶ 准入。手算平移 x 梯度与 native 最大绝对差 **9.25×10⁻⁶**；左右两组 score/梯度/Hessian 重加，H 的最大绝对差 **4.7×10⁻⁵**（Yaw 项量级较大；逐分量相对误差见 CSV/脚本）。在 A0 原生最终 T，独立最近邻均方 fitness 与 getter 最大绝对差 **4.87×10⁻⁷**。两次 A0 的终点、fitness、迭代数、路径长度逐帧完全相同。固定 T 的几何分组数值有资格；大位移重算会切换 DIRECT7 关联，不能以跨边界有限差分校验平滑 Hessian。H 是目标函数**局部曲率**，不是已标定绝对定位信息矩阵；按 `-H_xy` 的特征比描述二维局部形状，不将其当绝对位置可信度。

## E0a：正常信息与缺块

| 帧 | 原 F m² | 随机半数 ΔF | 方位半数 ΔF | 左侧点占比 | 左侧 Hxx / Hyy / Hyaw 占比 | `-H_xy` 特征比 |
|---|---:|---:|---:|---:|---:|---:|
| 22620 控制 | .185 | −3.1% | −13.7% | 7.7% | 1.8% / 6.0% / 2.2% | 2.02 |
| 22718 事件 | .298 | −1.7% | +58.8% | 4.9% | .1% / 1.1% / .2% | 3.21 |
| 23166 事件 | .157 | +1.1% | −3.8% | 0% | 缺测 | 3.15 |
| 38645 控制 | .175 | +33.5% | −41.1% | 16.4% | 9.3% / 15.0% / 5.2% | 3.29 |
| 41264 控制 | .204 | −4.3% | −25.9% | 5.5% | 8.0% / 1.4% / 17.9% | 2.99 |
| 41388 事件 | .218 | +4.8% | +40.9% | 4.6% | .1% / 1.6% / .2% | 2.92 |

相同删点数量下，F 的变化方向和幅度都取决于**空间组成**。正常控制帧 38645 随机半数使 F +33.5%，预定右侧方位缺块反而使 F −41.1%；这些是在固定 T、没有改变位姿时出现的评价器变化。`-H_xy` 特征比约 2.0–3.3；左右贡献非常不均，有的少量左侧点贡献了较大 Yaw 或横向比例，不能按点数简单裁掉。对 23166，当前 ROI 下源云完全单侧，丢失另一侧是否导致实际横向误差还缺 GT。六帧每个原点约对应 1.9–2.5 个 Gaussian；25.6%–34.4% 的 pair 有 q>11.345，但只占指数 score 权重 2.86%–4.38%。高 q 并不自动等于有害梯度：组梯度有抵消，少量尾部的净梯度与整体净梯度之比可被抵消放大。

地图 Gaussian 的每有效体素中位点数约 7–8，正则后最小/最大特征值比中位约 .45–.47、最小轴厚度约 .36 m。它显示当前 NDT 统计倾向宽 Gaussian；**原始高分辨地图邻域和真实面厚度尚未配对审计**，因此不能据此断言 MAD 风格法向约束一定更准。当前输出压缩掉了各侧/方位、重复 pair、局部曲率与有效支持的区别，值得作为下一步正常弯道精度研究的诊断信息。

## E0b：局部地图失配

22620 在历史 Match T 下，对冻结 ROI 的车体前右空间 `x∈[10,45)m, y∈[-35,0)m` 移除 2212 个 target 点，F **.185→6.029 m²**（32.5 倍），Gaussian pair **5071→4696**（−7.4%），native score **3032.64→2796.53**（−7.8%），Hxx **−3886.6→−3406.9**（曲率幅值 −12.4%）。这证明 F 变化同时包含目标最近邻尾部和实际优化支持丢失，不能把 F 的 32 倍变化解读为位姿误差 32 倍。第一个较小块 `[0,15)×[-10,10)` 删了 710 个 target 点但 pair/F/score 无动作；扩大块是为了形成有效支持损失，故大块结果是**探索性机制反例**，不作预登记候选晋级依据。[地图块数据](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/e0_mapdrop_wide.csv>)。

## A：尺度及 E1a 实际路径

[KISS 原式正常 shadow](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/a_shadow.json>) 用 SIM-1 的 4597 条 valid OMP Seed/Match，rmax=100 m、初始 σ=2 m、δ>.1 m 才更新累计 RMS。δ 中位 .44 m/P95 1.27 m/max 5.53 m；σ 中位 .779 m，最终 .754 m，历史最小约 .299 m。Oracle 同偏 1 m 且 Seed/Match 一致时 δ=0、σ 不动；一次 10 m 纠偏使 σ 从 2 升至 7.21 m，后续 δ<.1 时**不会遗忘**。这只是历史污染机制，连续真实错误 Seed 同步 scan/ROI 在本批输入中没有，不声称在线拒错。

保守支持定义为 `||Tp−μ|| ≤ √(11.345 λmax(C)) + τ`；它包含 Gaussian 置信椭球膨胀 τ 的全部点，不会误把长轴点按质心距离剔除。固定姿态与 A0 **全部迭代位姿**上，τ=6 m（KISS 初始 3σ）及 2.337 m（正常历史中位 3σ 的跨数据 shadow）均为 **0 个 pair 删除**。即便取 τ=.9 m（正常历史极低时段的约 3σ），终点每帧只删 0–8 个 pair，六帧路径最大每次迭代 3–13 个；终点被删 score 权重占比≤0.0005%，没有显示可分离的异常贡献。A0 两次重复的终点与迭代数完全一致。故 **NO-GO：当前保守球形硬门的这三个测试尺度，作为正常精度候选没有证据价值**；τ=.9 m 的微量动作也不能拿来宣称有益。这个结论不覆盖有界扩大 DIRECT7 搜索、连续权重或其他自适应机制，更不以固定 T 无动作否定动态方向。A1/A2 需要同一数据的因果尺度历史和 GT，当前不准入候选 align。

## B：预测不确定性传播

实际状态 `[δp_map,δv_map,δθ_right_body,δbg,δba]`；对车体/IMU 点 `u=q_base−l_IMU`，`x_map=p_IMU+R_map,IMU u`，一阶 Jacobian `J=[I,0,−R[u]×,0,0]`，所以 `Σpoint=J Pprior Jᵀ`，保留位置–姿态交叉项。四个距离/方位点的 [有限差分](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/b_synthetic.json>) 最大绝对误差 **1.92×10⁻⁸**。历史 R-G0 10 Hz `current()` 全 15×15 P 对两个 scan 的[离线 shadow](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e0_e1a_2026-12-10/b_archived_p_shadow.json>)：22620 的车体 40m/左 15m 点 map X 标准差 .222m，仅对角 P 则 .180m；距离和交叉项确有作用。但该 trace 是**另一回放**，快照分别早于 scan Header 52.8/152.8ms，且可能是先前 LiDAR posterior；不能作为本帧首次消费的严格因果 prior。B 数学验证 **GO**，在线关联候选 **证据不足**。不得以此直接放宽 fitness 或将其 Hessian 逆作独立 R。

## C：固定地图几何及下一步最小证据

正常控制帧左侧贡献、二维曲率比和宽 Gaussian 支持说明当前 front-end 可解释的方向信息未进入 LidarMatch，也提示可能存在空间覆盖/几何代表性瓶颈；目前没有独立 GT 或同一区域高分辨原始地图 PCA 对照，**尚不能证明重新加权会提升正常横向/Yaw 精度**。C 保持独立研究，下一项最小只读数据是 2–3 个正常高速弯的同 Header GT、真实预处理 source/ROI/首次消费 Seed，及对应固定地图原始邻域；离线比较原始面法向/厚度与 NDT 正则 Gaussian 的方向、重复关联和最终误差。B 另需同一帧首次消费前、时间对齐的完整 15×15 P 快照及 event 顺序。A 若再研究支持尺度，需同一前端序列的真实连续 Seed/Match/尺度版本和至少一个 GT 正确纠偏/错误匹配反例。这些是进入 E1a 的最小数据闭环；现有 12 帧无 GT 不用于精度晋级。

生产源码、默认 NDT/ESKF、R/P 和质量门未更改；未启动 bag 回放。构建、CSV、JSON 与参考 PCD 均位于外置卷。使用 [e0_verify.py](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e0_verify.py>) 可复核计数、score、fitness、分组与重复性；所有外置结果的 SHA256 见资格 JSON。E1b/E2/E3 的精度和 20/100Hz 验收仍以 [原预登记计划](06_FALSIFIABLE_EXPERIMENTS.md) 为准，本轮没有候选达到入口。
