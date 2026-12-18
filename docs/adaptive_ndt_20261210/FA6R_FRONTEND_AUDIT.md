# Phase FA6-R：前端评价资格与跨方法误差归因

本阶段从 FA6 基线 `8158bc7` 建立独立分支，并在用户提交的修复 `14f50b1` 之上复核。没有修改生产定位、ESKF、默认配置、地图或 bag；没有 push。

## 结论

- `14f50b1` 的方向报告修正确认有效。按真实目标获胜平面、权重和 Source 索引复核 69 个冻结终点后，G0 有 6 帧支持数变化；G1-A/G1-B 无变化；各臂工程资格没有翻转。配准终点本身没有改变。
- G3S 的稀疏点回退修复解决了由残差赢家支持度控制回退造成的结构切换代价跳变。它是独立的几何支持机制修复，不属于 G1 实际配准臂，不能据此声称定位改善。
- 原生 NDT 对全部 69 帧重放两次均 69/69 收敛且逐帧完全重复。与记录 Match 的位置差中位/P95/最大为 0.355/0.560/6.920 mm。
- 更新前 Prior 只能恢复 XY 位置代理：`Match.xy - raw_innovation.xy` 与 NM4 同 Header 横向先验记录最大差 `8.33e-17 m`。之前用滤波状态校正 `header_position_correction_m` 扣减 Match 的脚本语义不成立；该状态改变量不等于 raw innovation。Prior 的 Z 和完整姿态在归档中缺失。
- 85.8 s 直道窗的横向误差 P50：Seed 2.97 cm、Prior XY 代理 4.02 cm、NDT 14.23 cm、G1-B 4.48 cm、UDF 5.22 cm。G1-B/UDF 相对 NDT 改善约 10.60/9.61 cm，但均未超过 Prior 代理，表现为回到原有先验附近。
- 49、118.6、197.7 s 三个高速弯中，G1-B 相对 NDT 的横向配对中位分别恶化约 6.67、4.34、6.09 cm。UDF 成功交集分别为 −2.42、+1.10、−0.23 cm。没有跨弯晋级信号。
- P0 两个不等价研究 runner 的数值停止率仅为 L-BFGS-B 4/69、阻尼 GN 7/69；均不能作为合格的 point-to-plane 基准。
- NM5 八帧显示原生 NDT 的 GT 横向切片偏差与 Match 横向误差同向，固定关联后仍同向。现有分析没有找到在不知道 GT 时可跨场景识别的异常结构。新一轮三方法同位姿全梯度扫描未执行；没有证据满足预注册联合目标准入条件。

## 决策

不构造 FA6-R 联合目标，不扩展 T8 89 帧、独立高速弯或缺失工况。该结论表示当前输入和输出没有给出可在线识别的跨场景互补机制，不表示所有 NDT 与连续表面组合在数学上无效。

细项、全部终点、窗口摘要、目标剖面及门状态见外置归档：

- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/REPORT.md`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/qualification_audit.md`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/seed_prior_match_gt.csv`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/error_complementarity.json`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/gate_results.json`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/figures/e1_four_window_signed_lateral.png`

研究复现脚本位于 `research/adaptive_ndt_20261210/fa6r/evaluation/`。外置归档 `SHA256SUMS` 校验逐帧结果及生成报告。
