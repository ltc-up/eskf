# T8 单帧 LiDAR 因子的三种更新表达（2026-12-11）

## 结论

T8 有效 retry1 的 frame **1055** 提供一次真实、已接受的 scan-Header ESKF LiDAR 更新，足以核对**同一个现有 6D NDT 位姿因子**的 pose-Joseph、信息形式、相关残差形式是否各计数一次。三者在同一 15D 右误差 chart 的线性化修正、Joseph P 和 **SO(3) 右 Jacobian reset 后 P** 上以 `≤5×10⁻¹⁷` 一致；离线 pose-Joseph 的 K、S、位置修正与记录值分别差 `2.2×10⁻¹⁶`、0、`3.5×10⁻¹⁸`。这证明此**代数重表达与记录解析**正确，不构成新的点级 LiDAR 因子、协方差标定或精度增益。当前没有资格把原生 NDT 点目标 Hessian 逆当独立 R，也不能同时提交三个表达。

## 可用记录及时间身份

frame 1055 的 scan Header 是 `1796629251670411008 ns`，同 Header `observation_id=1055`、ESKF `event_id=26196`，实际 `LIDAR:ACCEPT` / `measurement_fused=1`。`capture_index.csv` 保存冻结 .8 m Source 2,465 点（FNV64 `8022340456711378209`）、ROI hash `16747539998065185847`、消费 Seed 和 NDT Match；`analysis/t8_gt_pairs.csv` 有该 Header 的离线 GT 插值。`seed_trace.csv` 保存前端消费时同状态完整 P，其状态 Header 比 scan 早 **278.008 µs**，发布比 Seed 接收早 **12.393 µs**。该 P 可作前端消费时的因果输入，不能冒充严格 scan-time update prior。

`eskf.yaml` 的 `research.export_lidar_matrices: true` 使 [retry1 output MCAP](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/output/output_0.mcap>) 的 `/localization/eskf/lidar_observation` diagnostic 含这次**配准完成后**的、scan-Header 更新前 15×15 `prior_state_covariance`、6×15 `observation_jacobian`、完整 6×6 `update_R`、6D `raw_innovation`、15×6 K 和 6×6 S；同目录 `events.csv` 单独记录事件、6D innovation、R 对角和 NIS。diagnostic 是真实后端更新先验的事后记录，**不可能作为前端当时可用的 scan-time P**。frame 1055 的 diagnostic prior base 位置与消费 Seed base 相差 **1.781 cm**，两份 P 的 Frobenius 差 **0.005961**；实际更新 NIS **0.337615**，不能由消费 Seed P 代入冒充。`states.csv` 虽含状态/P，但无该 scan Header 行；本实验取 diagnostic 的更新前 P，而不从 frontier 或相邻行插值。

## 三路径单次计数检查

固定一份原有 NDT `LidarMatch` 6D 位姿因子，直接使用 diagnostic 的同 Header `r,H,P,R`。R 是现有固定 pose R：位置 `.25 m²`、姿态 `(1°)²`，**不是 NDT Hessian 逆，也未重新标定**。pose 路径按源码 Joseph：`S=HPHᵀ+R`、`K=PHᵀS⁻¹`、`δx=Kr`、`P⁺=(I−KH)P(I−KH)ᵀ+KRKᵀ`。信息路径只加一次该因子：`Λ⁺=P⁻¹+HᵀR⁻¹H`、`δx=(Λ⁺)⁻¹HᵀR⁻¹r`。残差路径对同一个 6D 因子作可逆、位置和角度单位内的线性基变换 `A`，使用 `r'=Ar,H'=AH,R'=ARAᵀ` 的**完整相关** R 再做一次 Joseph；它并非六个独立点观测。三路径互斥，同一 `observation_id` 仅出现一次。

| frame 1055 核对 | 最大绝对差 |
|---|---:|
| 离线 K / S / `δp_map` 对记录值 | `2.22e−16` / `0` / `3.47e−18` |
| pose 对 information：`δx` / reset 前 P / reset 后 P | `4.94e−17` / `4.51e−17` / `3.12e−17` |
| pose 对相关 residual：`δx` / reset 前 P / reset 后 P | `1.04e−17` / `3.47e−18` / `3.47e−18` |

离线 IMU 位置修正为 `(0.006850,−0.006892,−0.017945) m`，右扰动姿态修正为 `(0.00005466,0.00068191,−0.00017491) rad`。由 Match 和创新重建 prior base 位姿，`R_prior=R_match Exp(−r_θ)`；由记录的 `H_{pθ}=R_prior[lever]×` 恢复杆臂 `(1.465,−0.172,0.353) m`，与配置一致。按源码 `p_IMU⁺=p_IMU⁻+δp`、`R⁺=R⁻Exp(δθ)` 注入，再取 `p_base⁺=p_IMU⁺−R⁺lever`；P 用 `B_{θθ}=J_r(δθ)` 的右 Jacobian reset 并对称化。reset 后 P 最小特征值 `5.16e−7`。现有后端真正接受的是 pose 路径，另外两路只是对它的代数表示，不是额外运行的融合事件。

同 Header SIM-0 GT 经原有坐标变换、相邻 10.007 ms GT 样本插值，prior→注入后 base 的 XY 误差为 `0.47070→0.46715 m`，有符号横向 `0.21429→0.20488 m`，纵向 `0.41910→0.41982 m`，yaw `0.09933→0.09022°`。因此该**单帧既有更新**使横向缩小约 `0.94 cm`，纵向略变差；GT 只用于事后评估，未进入因子、R 或帧选择。不能由此宣称三路径中任一路带来新的融合收益。

记录只导出了 `header_joseph_dp_map/body`，没有 scan Header 的完整 nominal posterior/P；`states.csv` 无该精确 Header 行，`events.csv` 的 before/after 是 DelayedReplay **frontier** 时刻，不能用它直接验证扫描时刻全后验。因此我们验证了记录的 K、S、NIS、δp，按照**实际源码**重构注入/reset 后的三个同等结果，但没有声称逐元素对照过一份不存在的记录后验。

## 点级方案仍缺的证据

冻结 Source/ROI/Seed/Match 和 scan-Header 后端 prior 并不提供一份经标定、具有空间相关性的 NDT **点级 likelihood**。NDT-OMP 是多 Gaussian score；对应会随迭代位姿变，Gaussian 厚度含地图/采样结构，点之间共享传感器姿态、地图误差和同一个 prior。局部 score Hessian 可作曲率诊断，不能直接取逆作为独立 6D R；把每个 point–Gaussian pair 当 iid 会重复计密集/共享信息。现有 `LidarMatch` 也不携带固定对应身份、地图 epoch 与点级残差/联合噪声矩阵供 DelayedReplay 逐次重放。因此现有资料**不能**把真正点级 residual 更新与 pose 更新按“同一 LiDAR 信息”作精度公平比较，也不支持 R/P、默认后端或事件接口的生产修改。

下一项最小可执行的点级测试须先在单帧冻结同一 `source/map_hash`、同一 scan-Header replay prior 与**一次**关联，预先定义点/地图相关噪声或有独立标定来源，构造 PSD 的 scan 信息与 identity；再验证它的线性化/重放、单次计数和正向 GT 作用空间。若这项资格缺失，只保留本页 6D 代数合同，不由帧1055 的等价数值推断点级融合优于当前位姿更新。严格线上使用还需证明 Seed→scan 的因果事件截止和传播，不可将 diagnostic 事后 prior 倒灌到前端。

## 复现

[单帧脚本](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/fusion_single_frame_update.py>) 从 `eskf_ndt_omp_t8_pass1_retry1/{capture/capture_index.csv,seed_trace.csv,events.csv,output/}` 通过 Header、observation ID 和 event ID 核对，并调用既有 [SIM-0 GT 变换](</home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/e1_geometry.py:48>)；[结果 JSON](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/analysis/fusion_single_frame_1055.json>) 保存在外置卷。脚本/结果 SHA-256 分别为 `01ec2f8afd34f4582a8fb656d95ebf643511c3d594492f7f04e13a88eaea4ee9` / `4b725ec8ab6dfea493b6e8116ed75586e9d5cbba8437a3be2b29fddc63408168`。源码依据：[LiDAR 线性化](</home/ltc/flyagle/eskf_localizer/src/measurements/lidar_pose.cpp:39>)、[Joseph 更新](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_filter.cpp:27>)、[右扰动 inject/reset](</home/ltc/flyagle/eskf_localizer/src/kalman_filter/eskf_state.cpp:46>)、[诊断矩阵导出](</home/ltc/flyagle/eskf_localizer/src/eskf_node.cpp:1252>)；完整融合防重复计数及 DelayedReplay 约束见 [13 设计](13_NEW_METHOD_FUSION_DESIGN.md)。
