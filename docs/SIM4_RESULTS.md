# SIM-4：停车段纵向偏差与 FAR 参考角信号评估

日期：2026-12-08。仅复用 SIM-1/SIM-2 已有 MCAP、profiler、事件 CSV 和 SIM-3 坐标/评分契约；未回放 bag、未改参数、未重跑配准，也未补录 Scan/ROI。所有位置误差均为**相对现行 GT 契约**的车体前向分量，正值表示输出沿 GT 前进方向超前；不据此认定哪一条物理分支正确。

## 结论

停车段 B/C 的正向偏差基本沿用实际配准 Seed。六个停车帧中，B 的 Seed / Match / ESKF Posterior 前向误差均值为 `+0.3965 / +0.3989 / +0.3969 m`，C 为 `+0.3523 / +0.3556 / +0.3532 m`。Match 相对 Seed 的额外变化均值分别仅 `+2.4 / +3.3 mm`，范围分别为 `−24.9…+26.9 mm` 和 `−15.5…+20.2 mm`；后端 Posterior 相对 Seed 均值只多 `+0.4 / +0.8 mm`。因此停车段误差主要是**既有状态/Seed 偏移的延续**，没有证据显示停车时 NDT 每帧继续累加同方向纵向偏移。

首个 B/C 共同扫描则呈现不同链路：Seed 约 `+1.5/+1.6 mm`，同 Header Prior `+1.1 mm`，NDT Match `+0.3244/+0.3292 m`，Posterior `+0.3122/+0.3168 m`；约 `+0.323/+0.328 m` 的 Prior→Match 位移被后端吸收约 `96%`。这是相对现行 GT 契约下，首批 NDT 观测引入共同偏差的证据，不足以判定真实 NDT 错配。下一步应先查**首批/低速纵向匹配及地图—点云—现行参考契约**，而非先调 ESKF 增益。

FAR 的原始参考 Roll/Pitch 在静止、直道、高速弯道均没有优于 ESKF B 的稳定证据；高速弯道的参考角误差明显更大。它是由 IMU 与速度/运动状态计算出的伪观测，不是独立姿态传感器。源码会把 Roll/Pitch 放入 EKF 更新通道，但归档没有该内部测量槽的残差、最终 outlier 决策或更新前后状态，故无法确认多少周期产生了非零修正。当前不建议把 FAR 参考角直接移植到 ESKF；如果未来做受控旁路试验，必须先记录该测量槽的 residual、有效融合位和前/后状态，并以同窗姿态测地误差和横向 P95 共同验收。

## 停车段：Seed → Match → 状态

下表列 B/C 同物理扫描 Header 的纵向误差，单位 m；`Seed` 在其自身 Header 评分（与扫描时刻相差不足 1 ms），`Prior/Match/Posterior` 是 B/C 固定事件回放在扫描 Header 的值。D 没有配准实际 Seed 记录，A 没有同事件 prior/posterior 诊断。`A S/M/State` 与 `D M/State` 为同目标 Header 的状态/位姿对照，不补造缺失字段。

| Bag Header (s) | 样本 | A Seed / Match / State | B Seed / Prior / Match / Posterior | C Seed / Prior / Match / Posterior | D Match / State |
|---:|---|---:|---:|---:|---:|
| 1796629150.368613 | 首个 B/C 共同帧 | — / — / — | +.0015 / +.0011 / +.3244 / +.3122 | +.0016 / +.0011 / +.3292 / +.3168 | +.3204 / +.3643 |
| 1796629606.070954 | 停车低偏差 | +.2215 / +.3643 / +.2215 | +.3743 / +.3752 / +.3822 / +.3754 | +.3414 / +.3436 / +.3462 / +.3437 | +.1596 / +.2541 |
| 1796629607.270999 | 停车低偏差 | +.2204 / +.2890 / +.2203 | +.3868 / +.3868 / +.3619 / +.3860 | +.3456 / +.3467 / +.3301 / +.3462 | +.0620 / +.0965 |
| 1796629610.371025 | 停车典型 | +.2204 / +.3536 / +.2203 | +.3953 / +.3963 / +.3886 / +.3961 | +.3520 / +.3528 / +.3557 / +.3529 | +.0371 / +.0070 |
| 1796629611.171004 | 停车典型 | +.2204 / +.4083 / +.2203 | +.3985 / +.3984 / +.4254 / +.3992 | +.3533 / +.3535 / +.3597 / +.3537 | +.0513 / +.0386 |
| 1796629614.571085 | 停车高偏差 | +.2205 / +.3460 / +.2204 | +.4121 / +.4119 / +.4128 / +.4119 | +.3601 / +.3602 / +.3605 / +.3602 | +.0586 / +.1188 |
| 1796629615.871079 | 停车高偏差 | +.2206 / +.4208 / +.2205 | +.4123 / +.4124 / +.4225 / +.4128 | +.3615 / +.3616 / +.3817 / +.3622 | +.1160 / +.1821 |

首帧中 Prior→Posterior 的位置修正为 B `+0.3111 m`、C `+0.3157 m`；停车六帧的 Prior→Posterior 均值仅 B `+0.00007 m`、C `+0.00008 m`。这与“偏移先在首批 Match 出现，随后停车状态主要延续既有偏移”一致。A 的停车 Match 误差高于其状态约 `0.07–0.20 m`，说明其输出没有简单跟随这些单帧 Match；因无同事件更新矩阵/决策，不能进一步解释其内部抑制机制。上述结论均受当前 GT 参考点契约限制。

可复算逐帧表：[`parking_selected_frames.csv`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4/parking_selected_frames.csv)；含完整 profiler/事件元数据的 JSON：[`parking_selected_frames.json`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4/parking_selected_frames.json)。停车选择窗口为 GT 速度低于 `0.2 m/s` 的末段 `1796629605.383363–1796629616.183366 s`；挑选六帧按 B/C 状态偏差幅值低、中、高分位，另列首个共同 B/C Header。无 Scan/ROI 重配。

## FAR 参考角、GICP 创新与输出姿态

所有比较限定在 FAR TSL 与 ESKF B 可插值的公共 Header 样本（位置四元数/GT 均沿用 SIM-3 契约）。角度单位为度，误差为 wrapped map Euler 分量；B 轴误差也用同一 Euler 分量口径。表中 `RMSE / |误差| P95`。工况定义沿用 SIM-3：静止 `v<0.2 m/s`，直道 `v≥10 m/s 且 |曲率|<0.002 m⁻¹`，高速弯道 `v≥25 m/s 且 |曲率|≥0.005 m⁻¹`。GICP innovation 是 FAR 记录的**LiDAR GICP 测量槽** Roll/Pitch residual，不是参考角自身 innovation。

| 工况 | 公共 N | FAR ref Roll | FAR ref Pitch | FAR 输出 Roll / Pitch | ESKF B Roll / Pitch | FAR GICP residual Roll / Pitch RMSE |
|---|---:|---:|---:|---:|---:|---:|
| 静止 | 4,435 | 0.73 / 1.50 | 2.20 / 5.14 | 0.008 / 0.014 | 0.131 / 0.065 | 0.018 / 0.016 |
| 直道 | 20,189 | 2.73 / 5.90 | 4.25 / 8.32 | 0.103 / 0.018 | 0.315 / 0.074 | 0.110 / 0.022 |
| 高速弯道 | 7,761 | 6.74 / 13.85 | 4.11 / 8.01 | 0.096 / 0.039 | 0.308 / 0.139 | 0.097 / 0.042 |

这里 FAR 输出姿态比 ESKF B 更接近现行 GT 契约，但**原始参考角并不更准**：高速弯道参考 Roll/Pitch RMSE 分别约 `6.74°/4.11°`，而 FAR 最终状态约 `0.096°/0.039°`、ESKF B 约 `0.308°/0.139°`。同一时段 GICP residual RMSE 约 `0.097°/0.042°`，它描述的是另一个测量输入相对 FAR prior 的残差，不能替代参考角 residual，也不能据此断定参考角更新贡献。

代表性连续高速弯道时序为 `1796629512.370080–1796629517.302076 s`（494 个约 100 Hz 周期，4.93 s）。逐帧 CSV 同时保留参考角、GT Roll/Pitch、FAR 状态、ESKF B 同时刻姿态误差、LiDAR GICP residual/R、有效标志及周期索引：[`far_high_speed_bend_reference_vs_state.csv`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4/far_high_speed_bend_reference_vs_state.csv)。全周期同类字段见 [`far_reference_angle_cycle.csv`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4/far_reference_angle_cycle.csv)，统计见 [`far_reference_angle_summary.json`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4/far_reference_angle_summary.json)。周期配对是 TSL/Odometry 同节点定时器发布序列配对，不是 LiDAR observation ID 关联；记录时间差 P50/P95/max 为 `0.056/0.185/2.818 ms`。

同一窗口按约 1 s 抽样的**误差/残差时序**（度）：

| Header (s) | 参考角误差 R/P | GICP residual R/P* | FAR 输出姿态误差 R/P | ESKF B 输出姿态误差 R/P |
|---:|---:|---:|---:|---:|
| 1796629512.370 | −4.854 / +2.783 | +0.079 / −0.020 | −0.088 / +0.013 | −0.054 / +0.013 |
| 1796629513.350 | +1.397 / −1.929 | +0.142 / +0.032 | −0.137 / −0.037 | +0.087 / −0.082 |
| 1796629514.342 | −10.534 / −4.015 | +0.113 / +0.051 | −0.110 / −0.048 | +0.435 / −0.000 |
| 1796629515.322 | −15.505 / +3.184 | +0.045 / +0.019 | −0.080 / −0.020 | +0.691 / +0.200 |
| 1796629516.310 | +2.994 / +8.565 | +0.044 / −0.022 | −0.056 / +0.005 | +0.669 / +0.298 |
| 1796629517.302 | −6.378 / +6.973 | +0.057 / −0.010 | −0.087 / −0.000 | +0.442 / +0.218 |

`*` GICP residual 是该周期 LiDAR 姿态测量相对 FAR 预测的残差；它与参考角测量来自不同槽位。表中逐点变化说明参考角误差与 GICP residual、最终姿态不能串成同一个测量创新链，需测量槽级日志才能判断参考角实际修正。

### 源码有效条件与证据边界

实际运行配置 [`far_state_params.yaml`](/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-2/far_lio_full1/far_state_params.yaml) 打开 `enable.reference_angle_measurement`，全局姿态测量使用 Mahalanobis outlier rejection；参考角配置给出 `R_init=[0.05, 0.1, 1e9]`、Roll/Pitch outlier bounds 各 `0.3 rad`、Yaw 关闭。FAR 版本为 SIM-2 记录的 `ef20510316ad1f8dbf2e428e4a193f700493eccd`。

在 [`state_estimation.hpp`](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/state_estimation.hpp) 的 `step()` 中，参考角由 `RefOrientationHandler` 基于滤波器上一状态、IMU 加速度/角速度和车体系速度导数计算；生成后将 Roll/Pitch 置入最后一个 orientation measurement slot，Yaw 不置入。[`ref_orientation_handler.hpp`](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/ref_orientation_handler.hpp) 显示其是运动学/惯性派生伪测量，并将反三角函数输入夹到 ±0.5。处理器前两次迭代返回 ERROR，此后返回 OK；状态机把 OK/WARN 设为有效，随后融合 mask 与该有效位相乘送入 EKF。就源码执行路径而言，记录的 46,988 个周期中有 46,986 个周期**具备被送入更新的条件**。

但不能从现有 MCAP 确认这 46,986 次都产生非零有效数值修正：TSL 没有单独导出参考角测量槽的 residual、outlier rejection 后残差、最终融合位、P/K 或更新前后姿态。TSL 中 `kalman_filter/lidar_gicp/res_phi/theta` 是 LiDAR GICP residual；`state_machine/valid_orientation/lidar_gicp` 的 100% 有效率只适用于 GICP，不代表参考角。故结论是：原始 FAR 参考角信号在当前评分下不适合作为可直接移植的姿态观测；FAR 最终状态的姿态优势来源仍不能归因给它。若要检验“参考角是否帮助 FAR”，最小缺项是参考槽逐周期 residual、Mahalanobis/outlier 后残差或融合 mask、以及同周期 prior/posterior（最好带 P/K）。本轮不做旁路实验。

复算命令（宿主机 ROS 2 Python 环境）

```bash
python3 research/sim4/analyze_archived_sim2.py \
  --output-dir /media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-4
```

脚本只读现有 SIM-0 GT、SIM-1/SIM-2 MCAP、B/C 事件 CSV 与 profiler；没有启动 ROS 节点或写回数据集。逐帧分析代码为 [`research/sim4/analyze_archived_sim2.py`](../research/sim4/analyze_archived_sim2.py)。
