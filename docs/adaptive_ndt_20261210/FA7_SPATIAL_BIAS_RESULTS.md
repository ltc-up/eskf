# Phase FA7 + FA7-M 结果报告

基线 `a8bfdaf9754603aefbe293aeac7f85400aee5c80`；研究分支 `codex/fa7-spatial-bias`。仅写研究 worktree 与外置归档，没有改生产定位、ESKF、默认配置、原始 bag 或地图，没有 push。主要结果由外置结构化逐帧记录生成。

## 结论

1. FA6-R 修复后的诊断可信度得到复核。E1 69个事件的 Prior 由 MCAP 同 Header/observation id raw innovation 重建，最大6D innovation复算差 `3.28e-16`；Seed Header 晚于 Scan 的 `37` 帧与较早的 `32` 帧已区分。重建 Prior 的完整姿态可用，与旧 FA6-R 只具 XY prior 代理的结论不同。E1全69帧 NDT相对 consumed Seed 的横向绝对误差配对改善中位 `-4.04`cm（正值改善），54帧变差；在37个初始横向误差小于5cm的帧中，32个NDT终点超过5cm。NDT相对更新前Prior的横向改善中位 `-3.51`cm。G1-B和UDF有效输出各自为 `67`/`33`，分别只在`21`和`3`帧上相对Seed横向变好；这说明匹配器常将原本横向较准的Seed拉偏。
2. 118.6s/197.7s 属于同一物理弯道重复经过，原报告 Gaussian key IoU 约99.1%；它们不能充当两个独立弯道。SIM-1 以 1m GT XY + 航向近似分箱的重复空间点显示 ESKF 横向误差复现范围中位约 2.23cm、生产 EKF 约5.97cm；生产 EKF 的 P95 重复范围较大，约0.845m。该分箱不是完整赛道圈次分割，运动及圈次因素仍可能混杂。118.6/197.7s同一弯两个E1窗口中，NDT横向误差各从 `+7.1` 到 `+14.5`cm及 `+5.5` 到 `+14.2`cm，UDF亦分别增长约7–9cm；Seed/Prior在对应窗维持近零横误差。增长摘要：window 4 NDT +7.1→+14.5 cm (Δ+7.4cm); window 4 UDF +6.4→+15.2 cm (Δ+8.7cm); window 4 G1B +19.2→+18.8 cm (Δ-0.4cm); window 6 NDT +5.5→+14.2 cm (Δ+8.7cm); window 6 UDF +5.8→+14.4 cm (Δ+8.6cm); window 6 G1B +16.4→+18.3 cm (Δ+1.8cm)。这支持匹配终点存在可重复同向偏差，但不能区分地图、采样/时间及共同目标偏差。
3. 同位姿方向分析实际执行40帧、6个固定姿态、3目标，共720条目标/梯度记录；补充固定切片与局部 nuisance relaxation 的剖面。Native PCL DIRECT7 精确 key 对照每帧 mismatch=0，12个哨兵的 Native score 最大相对复算差 `2.1e-07`。误差阶梯中，NDT 与 UDF/G1-B 在 NDT终点常出现方向分歧；UDF 的 1cm 朝GT试探在4窗40帧均降低其目标，但这是GT事后诊断，不构成可在线识别的选择器。
4. 实际端点收益仍高度场景依赖：
- Window 1 UDF minus NDT absolute lateral error (positive = improved): paired median -1.54 cm.
- Window 1 G1B minus NDT absolute lateral error (positive = improved): paired median -6.83 cm.
- Window 2 UDF minus NDT absolute lateral error (positive = improved): paired median +9.59 cm.
- Window 2 G1B minus NDT absolute lateral error (positive = improved): paired median +10.60 cm.
- Window 4 UDF minus NDT absolute lateral error (positive = improved): paired median +0.94 cm.
- Window 4 G1B minus NDT absolute lateral error (positive = improved): paired median -4.35 cm.
- Window 6 UDF minus NDT absolute lateral error (positive = improved): paired median +0.02 cm.
- Window 6 G1B minus NDT absolute lateral error (positive = improved): paired median -5.50 cm.
   Window 4/6 是同一物理弯。G1-B 在 bend_A 与重复 bend_B 明显拉偏；UDF 在弯窗收益小或没有，直道收益明显。没有满足“多独立弯道 + 非GT可识别互补”的 joint 准入条件，因此没有实现联合目标。
5. GT下同源原始地图与冻结0.8m ROI的最近邻残差对比显示 ROI密度降低时 Source→map 最近距离中位增大（frame 474: raw-vs-ROI nearest median 0.083/0.307m; frame 843: raw-vs-ROI nearest median 0.063/0.262m; frame 1170: raw-vs-ROI nearest median 0.058/0.297m; frame 1911: raw-vs-ROI nearest median 0.059/0.304m）。原始地图由同一 Yas-North 地图降采样关系产生，距离优势是密度效应，不是独立物理真值或定位精度证明。
6. Seed 扰动在3个不同弯道和1个直道完成108次配准（名义 + 8个方向扰动 × 4场景 × 3方法）；NDT 36/36 converged/success; UDF 36/36 converged/success; G1B 35/36 converged/success。NDT与UDF在多数扰动初值回到较紧终点簇，G1-B在不同弯窗的终点离散明显，存在盆地敏感性。它验证收敛域差异，不证明某方法的绝对精度普遍更好。
7. 生产 EKF 源码确实使用六状态平面模型和仅 `vx,wz` 速度量测；converter 发布 Kistler 双轴，但生产 EKF measurement update 不用 `vy`。系统级 SIM-1 高速弯横向 P95 为 ESKF `0.347`m（n=7756）、生产 EKF `1.001`m（n=7759）；不能将该差异归因到一个运动方程。经 URDF 杆臂修正的 M-A/M-B仅为开环参考：0.5s lateral |error| median M-A/M-B 0.127/0.089m; 1s lateral |error| median M-A/M-B 0.440/0.279m; 2s lateral |error| median M-A/M-B 1.055/0.767m; 5s lateral |error| median M-A/M-B 1.184/1.105m; 10s lateral |error| median M-A/M-B 1.121/1.108m；M-B短时弯道有局部改善，直道/另一弯有退化；原生 ESKF C/D/E因果消融及运动 Seed→NDT未执行。

## 数学与数值资格

- NDT objective 为负原生 DIRECT7 score；右扰动与 translation/rotation 以 Source RMS 杠杆臂统一尺度。精确 C++/PCL key 导出验证 DIRECT7 identities，消除了此前通过 mean 值反推 key 的实现错误；该无效旧结果不参与本报告。
- 六维解析梯度在局部平滑处做中心有限差分。NDT/UDF/G1B 的汇总中位归一误差分别约 `2.4e-09` / `3.8e-06` / `1.3e-06`。全体最大值受 DIRECT7、UDF cell 与结构/支持边界跨越影响，不能当作光滑区错误；NDT光滑检查接近机器误差，UDF/G1B中位亦在小误差范围。边界探针独立作为非光滑诊断，未拿局部二阶曲率解释为协方差。
- 结构分解、权重梯度、有限支持转场梯度均来自 G1-B 实际获胜结构和真实 Source index。目标方向与GT纠偏方向的相似度仅作离线归因。

## 运动因果边界

M1按两个运行各自真实 Header 插值同一 GT，而非按CSV行号。其系统差异真实存在，但车速、地图位置、侧滑、航向误差和运行时序相互相关；完整圈次/物理段匹配仍为近似。M2只隔离同一 yaw/vx 下是否积分修正后的 `vy`；5个 anchor 中 118.6/197.7s 同一弯道重复，不视为独立样本。无严格同初态 15D ESKF C/D/E 事件回放时，不能因 M-B某些短窗改善建议替换模型。

## 证据与复现

- 同位姿目标与梯度：`objective_profiles/same_pose_objectives.json`、`same_pose_objectives.csv`。
- 固定/松弛剖面：`objective_profiles/lateral_yaw_profiles.json`、`objective_profiles/nuisance_lateral_yaw_profiles.json`。
- 完整E1误差链：`seed_prior_match_gt.csv`、`prior_reconstruction.json`、`validity_sets.json`。
- 跨圈/运动：`track_spatial_bias.csv`、`cross_lap_repeatability.json`、`physical_bend_comparison.csv`、`motion/motion_prediction.csv`。
- Seed盆地：`seed_perturbation/seed_perturbation.csv`。
- 地图几何密度：`geometry_residuals.csv/json`。
- 分类：`gate_results.json`、`negative_results.md`；全量散列：`SHA256SUMS`。
- 研究工具：`research/adaptive_ndt_20261210/fa7/`。大体积数据和完整运行记录留在本阶段外置目录。

复现核心命令：

```sh
python3 research/adaptive_ndt_20261210/fa7/evaluation/aggregate_fa7_results.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/validate_same_pose_math.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/seed_perturbation_diagnostic.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/geometry_residuals.py
python3 research/adaptive_ndt_20261210/fa7/evaluation/finalize_fa7.py
```
