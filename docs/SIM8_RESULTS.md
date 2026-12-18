# SIM-8 结果记录

> 日期：2026-12-09。设计基线：`docs/SIM8_DESIGN.md`（988 行，sha256 `964625b5f487b3705d8e8edd2bca5a481cf8b2c343e80846ded6713f842500a1`）；独立评审：`docs/SIM8_REVIEW.md`（sha256 `33019b504a55670cca5550ab87185eb8be782432749bcbe8d930bed954670473`，§19 结论 PASS，仅要求文字/证据修正）。
>
> 本文只记录最终构建（2026-12-09 04:27 安装，与 `build_provenance/validated_0427/` 逐字节一致）上重跑的结果。历史预修复数据只用于说明失败原因，不作为结论。

## 1. 结论

1. **C1（观测侧可信度与速度源准入）在实车 19.3 Hz Loop8 与 10 Hz 仿真回放上均可稳定运行**：正常数据无抑制、无误拒；Loop8 正常段 0 hold、0 veto；NDT 高适应度正确帧接受率 99.89%（10 Hz）与 100%（19.3 Hz）。
2. **Kistler 1 s 速度故障下，C1 抑制显著降低故障后误差**：K 故障后 5 s XY RMSE 0.529408→0.378840 m，K2 0.903529→0.759590 m；K2 故障窗峰值 1.287646→1.170126 m。检测标志（OpticalFault）延迟 +0.701 s，满足 ≤0.8 s。
3. **但有效抑制延迟（首个被丢弃的 Kistler 样本）为 +0.851/+0.841 s（10 Hz），超过 0.8 s**；故障窗内仅抑制 14%/15% 的错误样本（Loop8 40.6%），**“错误接受相对下降 ≥50%”未达到**；故障结束后仍继续抑制 67/49/112 个正确的 Kistler 样本，**“正确观测拒绝不高于基线”未达到**。
4. **C2（短时预测侧修正）在全部闭环数据中未激活**：rho_p=SUSPECT 出现 55–95 帧/次，进入 Watching，但从未满足 Recovering 守卫，corr_total、beta、c_actual 全程为 0。C2 仅有 16 个单元测试覆盖，**闭环状态修正能力未得到数据验证**。
5. 正常数据唯一一次 NDT hold（10 Hz，1/938=0.107%）由 **三维位置残差的竖向分量**（|r_z|≈1.20 m，平面仅 0.223 m）触发；实现与设计 `r=z−pred` 一致，不是逻辑缺陷，但 trace 只导出 r_x/r_y，造成可解释性缺口。10 Hz“正常观测损伤 ≤0.1%”因此**边际未通过**；19.3 Hz 为 0。
6. 总体判定：**C1 可用但验收矩阵多项未通过；C2 未验证**。本阶段应作为“C1 抑制路径成立、修正路径缺失、若干验收项失败”的记录收口，不应宣称 SIM-8 全部验收通过。

## 2. 实现与运行范围

- 15D 右误差 ESKF 与 Joseph 更新不变；NDT-OMP 前端不变；未做全局重定位、BBS、多 Seed、双滤波器。
- `Sim8CredibilitySupervisor`（`include/eskf_localizer/sim8_credibility_supervisor.hpp`、`src/sim8_credibility_supervisor.cpp`）：
  - V1：Kistler/Wheel 0.5 s 端点运动增量窗口（容差 0.40 m），`match(Kistler) ⇔ window_long_ok(Kistler) ∧ window_long_fail(Wheel)`，反向同理；两源均通过 → AMBIGUOUS。
  - 零速/卡死 dwell 0.5 s；`suppress` 0.5 s 可续期至 2.0 s；`fallback=true` 时 Kistler 故障由 Wheel 回退。
  - C1c：`||r||>0.50 m` 且（残差跃变 >0.50 m 或短时一致性残差 >0.50 m 且运动一致）进入 watch；hold 最长 2.0 s；hold 不调用 `update()`。
  - C2：Watching→Recovering 有界先验膨胀（P5/P6 归因、逐帧 `c_max`、`corr_total≤2.0 m`）；本次数据未进入。
- 监督器状态随 `DelayedReplay` 快照保存/回滚；速度环 256 项（覆盖 250 Hz 下 0.5 s 窗口）；状态 15,208 B，快照约 17.3 KB。
- 运行配置：`sim8.enable`、`sim8.motion.enable`、`sim8.velocity.fallback`、`sim8.recovery.enable` 全开；`sim8.motion.sigma_floor_m=0.1`；阈值保持设计值，未做参数扫描。

## 3. 数据、场景与环境

| 场景 | 数据 | 频率 | 时长 | 说明 |
|---|---|---|---|---|
| N | SIM-1 正常回放（Seed 轨迹为参考） | NDT 10 Hz | 100 s | 正常精度与误伤 |
| K | 正常数据注入 Kistler 1 s 错误速度（`kistler_dvx1_64_65`） | NDT 10 Hz | 100 s | 故障窗约 1 s |
| K2 | 正常数据注入 Kistler 1 s 错误速度（`kistler_dvx1_68_69`） | NDT 10 Hz | 100 s | 故障窗约 1 s |
| L8 | T7 Loop8 实车正常段（`loop8_norm_1802_60`） | NDT ≈19.3 Hz、Kistler/Wheel ≈250 Hz | 60 s | 无在线 GT |
| L8K | T7 Loop8 实车注入 Kistler 1 s 错误速度（`loop8_kistler1_1802_60`） | 同上 | 60 s | 无在线 GT |

- 地图：`/home/ltc/flyagle/data/map_data/map_1224.pcd`（sha256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`）。
- 大文件全部位于 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/`；T7 只读；生产仓库未修改。
- GT 只离线用于注入设计与评分；监督器在线不使用 GT。
- 注意：各臂“首个 NDT”时刻存在最多约 0.1 s 的启动抖动，`windows_rel_to_first_ndt_s` 随之平移；故障窗时长固定为 1 s，但绝对起点按各臂首个 NDT 定义。

## 4. 构建与运行溯源

| 项 | 值 |
|---|---|
| 运行相关源码 | `src/delayed_replay.cpp`（02:52）、`src/state_estimator.cpp`（04:00）、`src/eskf_node.cpp`（04:08）、`src/sim8_credibility_supervisor.cpp`（内容哈希 `f0413f18…`）、头文件（`6b071b26…`） |
| 端点积分修正 | `integrateRing` 双端闭合 + 线性插值（避免一个采样周期×速度的系统偏差） |
| 最终安装 | 2026-12-09 04:27:04，`/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/install/eskf_localizer/lib` |
| `libeskf_core.so` | sha256 `6ef0d62dcdf32d9aac80b108c03d40a88a2a9e52350b50fef399bebde7643849` |
| `eskf_node` | sha256 `2ba2ce2d6e1d14014559fd46b5b9482b898e621c69c20e0d8a8fd63d4152ec43` |
| 备份 | `SIM-8/build_provenance/validated_0427/`（与安装逐字节一致） |
| E5 运行 | N_sim8c 04:28:24–04:30:25；K_sim8c 至 04:33:10；K2_sim8c 至 04:35:44 |
| 复现重建 | 2026-12-09 04:47 由同源码重建，两文件哈希与备份完全一致（可复现构建） |
| 测试 | 9/9 ctest 通过；SIM-8 专项 gtest 51 项（C1 22、C2 16、fixed 7、supervisor 6） |

说明：Loop8 r2 运行（04:12–04:16）使用同一源码状态下的安装；其后 04:22 的头文件修改仅新增诊断字段（`window_dpl`、`frame_base_nis`、`frame_r_x/y`、`last_beta_sign_ok`、`would_be_veto`），均不参与判定；04:27 的最终安装仅比 Loop8 构建多这些诊断字段，故 Loop8 结果仍代表同一算法行为。

## 5. 正常数据（10 Hz，100 s）

### 5.1 精度（Seed 参考，全窗口）

| 指标 | N_base | N_sim8c | Δ |
|---|---:|---:|---:|
| XY RMSE (m) | 0.338980515 | 0.339070869 | +0.000090354 |
| XY P95 (m) | 0.474282251 | 0.476286955 | +0.002004704 |
| XY P99 (m) | 0.504102571 | 0.504468095 | +0.000365524 |
| 纵向 RMSE | 0.294220009 | 0.294444879 | +0.000224870 |
| 纵向 P95 | 0.457400391 | 0.458503605 | +0.001103214 |
| 纵向 P99 | 0.484803129 | 0.486393751 | +0.001590622 |
| 横向 RMSE | 0.168351942 | 0.168140618 | −0.000211324 |
| 横向 P95 | 0.251191432 | 0.247433262 | −0.003758169 |
| 横向 P99 | 0.338635019 | 0.338456234 | −0.000178784 |
| yaw RMSE (°) | 0.113991276 | 0.113049014 | −0.000942262 |
| yaw P95 (°) | 0.284857741 | 0.284523253 | −0.000334489 |
| yaw P99 (°) | 0.352174340 | 0.351300329 | −0.000874010 |

纵向/横向/yaw 的 RMSE/P95/P99 全部在 +0.002 门限内；XY P95 的 +0.002005 略超门限，但 §13.1 的约束行是纵向/横向分轴指标。结论：**正常精度不退化（PASS）**。

### 5.2 观测使用

| 计数 | N_base | N_sim8c |
|---|---:|---:|
| NDT 帧 | 935 | 938 |
| NDT hold | 0 | 1（`SIM8_UNEXPLAINED_RESIDUAL`） |
| Kistler 融合 | 9377 | 9381 |
| Wheel 融合 | 3542 | 3546 |
| NDT 最大单帧变化 (m) | 0.311878 | 0.312545 |

- 唯一 hold 帧：绝对 stamp `1796629202069771008`（相对首个 NDT 51.801 s）。
- 该帧判定量 `||r||=1.221966742 m`；trace 导出 `r_x=−0.200185192`、`r_y=0.097364851`，平面范数 0.222607335 m，**隐含竖向分量 |r_z|=1.201519327 m**；`base_nis=10.789562`，trust=Agree，phase=Tracking，`prev_r=0.268827`（残差跃变 +0.953 m 触发 watch）。
- 即：hold 由 NDT 地图竖向跳变触发，平面位置残差正常。实现按 `r=z−pred` 使用三维位置残差，与设计一致；但 trace 未导出 r_z，造成“r=0.223 却 hold”的表面矛盾。
- 该帧未融合对 XY 精度的影响不超过 0.0001 m（N_sim8c−N_base RMSE +0.00009 m）。
- 正常 Wheel 超读段（41.0–43.5 s，后轮比 Kistler 高约 1.0–1.4 m/s）：V1 在 41.4–43.3 s 标出 14 个 WheelFault NDT 帧；基线臂与 SIM-8 臂在该区间均无物理 Wheel 样本被融合（Kistler 覆盖下 Wheel 物理事件本来就不进入融合），因此**无融合样本损伤**；零速/卡死规则未触发。

## 6. Kistler 1 s 速度故障（10 Hz，100 s）

故障窗：K `[1796629208.168824, 1796629209.168824]`；K2 `[1796629212.168824, 1796629213.168824]`。

### 6.1 精度（Seed 参考）

| 窗口/指标 | K_base | K_sim8c | K2_base | K2_sim8c |
|---|---:|---:|---:|---:|
| 全窗口 XY RMSE | 0.346419 | 0.338110 | 0.395860 | 0.377463 |
| 故障窗 XY RMSE | 0.469306 | 0.437875 | 0.906479 | 0.885214 |
| 故障窗 XY P95 | 0.741640 | 0.643163 | 1.247791 | 1.128587 |
| 故障窗 XY P99 | 0.759783 | 0.679645 | 1.278502 | 1.162147 |
| 故障窗 XY max | 0.768901 | 0.686752 | 1.287646 | 1.170126 |
| 前 5 s XY RMSE | 0.150346 | 0.144595 | 0.302271 | 0.301865 |
| 后 5 s XY RMSE | 0.529408 | 0.378840 | 0.903529 | 0.759590 |
| 后 5 s XY P95 | 0.732026 | 0.493665 | 1.265911 | 1.065020 |
| 后 5 s XY P99 | 0.773206 | 0.494496 | 1.291067 | 1.084979 |
| 后 5 s XY max | 0.780833 | 0.505147 | 1.300232 | 1.095251 |
| 故障窗 yaw RMSE (°) | 0.094279 | 0.097635 | 0.195749 | 0.184391 |
| 后 5 s yaw RMSE (°) | 0.151571 | 0.134129 | 0.400205 | 0.365582 |
| 后 5 s yaw P99 (°) | 0.264023 | 0.282053 | 0.548565 | 0.511514 |

- 后 5 s 平面误差显著下降（K −0.151 m RMSE，K2 −0.144 m），说明抑制阻止了故障速度继续灌入。
- K 后 5 s 的 yaw P99/max 略差（+0.0180°/+0.0279°），仍远小于 0.5° 边界。
- K2 故障窗峰值 1.170 m，**仍高于 1.0 m 的“状态修正峰值”验收值**（基线 1.288 m，改善 9%）。

### 6.2 抑制审计（事件流）

| 项 | K_sim8c | K2_sim8c |
|---|---|---|
| Kistler 样本数（基线） | 9291（9381） | 9302（9371） |
| 首个 Kistler 丢弃时刻（相对故障起点） | +0.8512 s | +0.8413 s |
| 抑制区间 | +0.8512…+1.6712 s | +0.8413…+1.4913 s |
| 连续抑制时长 | 0.820 s（81 样本） | 0.650 s（64 样本） |
| 故障窗 [0,1] 内被抑制 | 14/100（14%） | 15/100（15%） |
| 故障结束后仍抑制的正确 Kistler | 67 样本 | 49 样本 |
| 首个 OpticalFault 判定帧 | +0.701 s | +0.701 s |
| 故障起点瞬态误归因 | 1 帧 WheelFault（+0.301 s） | 无 |
| Wheel 回退融合增量 | +72（3546→3618） | +60（3536→3596） |

- 有效抑制延迟超过 0.8 s 约 0.04–0.05 s；判定标志本身 0.701 s 达标。
- 抑制窗口比故障长约 0.49–0.67 s，是“正确观测被拒绝”的直接来源。
- K 在 +0.301 s 出现一帧 WheelFault（match=Kistler），随后进入 Ambiguous，+0.701 s 起稳定为 OpticalFault；K2 无此瞬态。

## 7. 实车 Loop8（19.3 Hz，60 s）

### 7.1 正常段（L8_sim8_r2）

| 项 | L8_base | L8_sim8_r2 |
|---|---:|---:|
| NDT 帧 / hold / reject | 1081 / 0 / 0 | 1081 / 0 / 0 |
| Kistler 融合 / 抑制 | 13514 / 0 | 13513 / 0 |
| Wheel 融合 | 1 | 0 |
| trust 计数 | — | Agree 1080，None 1 |
| match(Kistler)/match(Wheel) | — | 5 / 2（均未触发动作） |
| NDT 最大单帧变化 (m) | 1.245278 | 0.346890 |
| Seed 单帧最大跳变 (m) | 1.418217 | 0.712772 |

正常实车段无 hold、无 veto、无抑制；NDT 最大单帧变化显著小于基线。无 GT，`posterior_vs_ndt` P95 0.5387 m 对基线 0.5372 m（不构成精度结论）。

### 7.2 故障段（L8K_sim8_r2）

| 项 | L8K_base | L8K_sim8_r2 |
|---|---:|---:|
| Kistler 样本 | 13490 | 13300 |
| Wheel 融合 | 1 | 216（回退） |
| NDT 帧 / hold | 1079 / 0 | 1081 / 0 |
| 抑制区间（相对故障起点） | — | +0.5928…+1.4529 s |
| 连续抑制时长 | — | 0.8601 s（214 样本） |
| 故障窗 [0,1] 内被抑制 | — | 102/251（40.6%） |
| 故障后仍抑制的正确 Kistler | — | 112 样本 |
| 首个 OpticalFault | — | +0.544 s |
| trust 计数 | — | Agree 1062，OpticalFault 14，Ambiguous 4，SingleSource 1 |
| NDT 最大单帧变化 (m) | 1.496875 | 0.430068 |
| Seed 单帧最大跳变 (m) | 2.352625 | 1.365803 |

实车故障段：Kistler 故障期间 Wheel 与 NDT 一致、Kistler 偏离（制动工况，Wheel 比 Kistler 低 0.8–1.7 m/s），归因为 OpticalFault 正确；但 40.6% 的窗内抑制仍不足以达到 50% 的错误接受下降门限，且故障后继续拒绝 112 个正确样本。

## 8. C1/C2 行为审计

| 项 | N_sim8c | K_sim8c | K2_sim8c | L8K_sim8_r2 |
|---|---:|---:|---:|---:|
| rho_p=SUSPECT 帧 | 55 | 59 | 55 | 95 |
| phase=Watching 帧 | 54 | 58 | 55 | 95 |
| phase=Ambiguous 帧 | 8 | 8 | 0 | 0 |
| phase=Recovering/Confirming | 0 | 0 | 0 | 0 |
| d_P_candidate 有效帧 | 875 | 867 | 858 | 1043 |
| corr_total / beta / c_actual 最大值 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| sentinel / fitness bypass / would_be_veto | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |

- C2 进入守卫在全部数据上均未满足；`corr_total≤2.0 m` 只是“0 动作”下的平凡成立，不代表修正能力已验证。
- 因而“状态修正峰值、故障结束 0.8 s 恢复、逐帧输出连续性、c_max 限幅、达到上限转 AMBIGUOUS”等验收项均**未验证**；仅有 16 个 C2 单元测试。

## 9. 验收矩阵（对照设计 §13.1）

| # | 验收项 | 结果 | 证据/说明 |
|---|---|---|---|
| 1 | 正常 XY RMSE ≤ 基线+0.002 m | PASS | +0.000090 m |
| 2 | 纵向/横向 RMSE/P95/P99 ≤ +0.002 m | PASS | 最差纵向 P99 +0.001591 m |
| 3 | yaw RMSE/P95/P99 ≤ +0.002° | PASS | 全部为负 |
| 4 | 正常观测损伤 ≤0.1%（10/19.3 Hz 分列） | **FAIL（10 Hz）/ PASS（19.3 Hz）** | 1/938=0.107%；Loop8 0/1081 |
| 5 | 错误接受相对基线下降 ≥50% | **FAIL** | 14%（K）/15%（K2）/40.6%（Loop8） |
| 6 | 正确观测拒绝不高于基线 | **FAIL** | 故障后正确 Kistler 被抑制 67/49/112，基线 0 |
| 7 | 正常 NDT hold 率 ≤0.1% | **FAIL（10 Hz，边际）/ PASS（19.3 Hz）** | 0.107% / 0 |
| 8 | 故障→veto/abstain 延迟 ≤0.8 s（1/2 s 故障） | 判定标志 PASS；有效抑制 10 Hz FAIL / 19.3 Hz PASS；2 s 故障未验证 | 0.701/0.701/0.544 s；抑制首样本 0.851/0.841/0.593 s |
| 9 | 逐帧源/veto 审计 100% | PASS | 97 列 trace 全覆盖 |
| 10 | 高适应度正确 NDT 接受率 ≥99% | PASS | 937/938=99.89%；Loop8 1081/1081 |
| 11 | 记录实际 R/K | PASS | R0–R2=0.25 m²，R3–R5=3.0461741978670857e-4 rad²；Kistler 方差 0.26、Wheel 方差+0.25 |
| 12 | 状态修正峰值 ≤1.0 m（+1 m/s 1/2 s）；故障结束 ≤0.8 s 恢复 | **未验证 / FAIL（K2 1.170 m）** | C2 未激活；K2 峰值仍 >1.0 m |
| 13 | corr_total ≤2.0 m；达上限转 AMBIGUOUS | 未验证 | C2 未激活，corr_total=0（平凡） |
| 14 | 后 5 s 残差 ≤ 基线+0.10 m | PASS（10 Hz） | K 0.3788 vs 0.5294；K2 0.7596 vs 0.9035；Loop8 无 GT |
| 15 | 速度/yaw/bias 一致性；无二次漂移 | 未验证 | trace 无 bias/速度误差序列；yaw 后 5 s P99 K +0.018° |
| 16 | 稳定偏移错误接受不高于基线、C2=0；错误跳变 0；无 >1 m 不可恢复污染 | **未满足** | K2 后 5 s max 1.095 m、故障窗 1.170 m；C2=0 |
| 17 | 监督器 P99 ≤10 µs/帧；融合 P99 增量 ≤5% | 未验证 | 本次 trace 无计时列 |
| 18 | 输出连续性 ≤1.05·c_max；相邻加速度 ≤1.5×基线 | 未验证/N/A | 无 C2 动作 |
| 19 | 记录 Seed 单帧最大变化；无 >0.5 m Seed 步进 | 已记录；**FAIL（实测）** | 10 Hz 1.0119 m（各臂一致，基线同等）；Loop8 0.713/1.366 vs 基线 1.418/2.353 |
| 20 | DelayedReplay 回滚/迟到事件 0 diff | PASS | 7 个 replay 单测 + 9/9 ctest |
| 21 | 10 Hz 与 19.3 Hz 分列报告 | PASS | 本文分开记录 |

## 10. 失败与边界记录

1. **有效抑制延迟**：判定在 +0.7 s 已给出，但首个被丢弃样本在 +0.85 s，原因是抑制窗口从判定帧的快照生效后才作用于后续物理 Kistler；10 Hz 下超 0.8 s 门限 0.04–0.05 s。
2. **错误接受下降不足**：抑制区间短于故障窗（K 0.82 s、K2 0.65 s、Loop8 0.86 s），且故障窗内只有部分重叠；需更强的准入/更早生效，但这会加大正确样本误伤，属于设计权衡，未在本阶段调参。
3. **故障后继续拒绝正确 Kistler**：抑制窗口续期 0.5 s（可至 2.0 s）使 K/K2/Loop8 分别多抑制 67/49/112 个正确样本；这直接违反“正确观测拒绝不高于基线”。
4. **NDT 竖向残差导致的正常 hold**：1/938=0.107%，边际超过 0.1%。实现按三维位置残差判定，设计 `r=z−pred` 也如此；但 trace 与验收分析最初只看到 r_x/r_y，说明“只看平面残差”会误判正常帧。建议后续 trace 增加 r_z（本次为不改动已验证二进制，未实施）。
5. **C2 完全未进入闭环**：rho_p Suspect 与 Watching 均出现，但 P5/P6 归因、干预带与持续性守卫从未同时满足；因此“短时状态修正”这一核心目标在数据上未得到验证，仅有单元测试。
6. **K2 残留误差**：故障窗峰值 1.170 m、后 5 s 窗口 max 1.095 m，均高于 1.0 m；虽然比基线（1.288/1.300 m）改善，但未满足“无 >1 m 不可恢复污染”。
7. **Seed 步进**：10 Hz 各臂（含基线）均出现 1.0119 m 单帧步进，说明该步进来自回放/Seed 注入本身，而非 SIM-8；按验收字面仍记录为 FAIL，不能归因于本模块。
8. **未执行/未测量**：2 s 故障、0.5 s 故障、纯 IMU 臂、监督器/融合计时、C2 闭环恢复时间、输出加速度连续性。设计允许 0.5 s 故障记为“基线安全”，本次未跑；2 s 故障按设计应至少一次进入 Recovering，本次未验证。
9. **Loop8 无在线 GT**：实车段只能给 posterior/Seed 相对 NDT 的统计与事件审计，不能给出绝对精度结论。
10. **启动抖动**：各臂首个 NDT 差最多 0.1 s，NDT 帧数 926–938 不等；故障窗按各臂首帧相对定义，比较时已按窗口统计，但绝对时间对齐存在 ~0.1 s 不确定度。

## 11. 复现

```bash
source /opt/ros/jazzy/setup.bash
source /home/ltc/flyagle/auto-eagle/install/setup.bash
source "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/setup.bash"
export LD_LIBRARY_PATH="/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/install/eskf_localizer/lib:$LD_LIBRARY_PATH"
cd /home/ltc/flyagle/eskf_localizer
bash research/sim8/e5_final.sh          # N/K/K2 三臂，100 s，domain 192
```

Loop8 两臂（正常/故障）见 `research/sim8/loop8_e6de.sh` 与 `research/sim8/run_loop8_window.py`，运行目录为 `SIM-8/loop8/L8_sim8_r2`、`SIM-8/loop8/L8K_sim8_r2`。

构建与测试：

```bash
cmake --build /media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/colcon_build/eskf_localizer -- -j32 -l32
cmake --install /media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/colcon_build/eskf_localizer
cd /media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/colcon_build/eskf_localizer && ctest --output-on-failure
```

## 12. 归档与哈希

- 归档目录：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/archive/SIM8_final_2026-12-09/`，含 `docs/`、`scripts/`、`provenance/`、14 个闭环与 8 个 Loop8 运行的小产物（events/states/score/日志，不含 52 GiB 回放 MCAP）、输入哈希、`MANIFEST.sha256`（768 个文件）与 `ARCHIVE.md`。
- 整包：`SIM8_final_2026-12-09.tar.gz`（约 132 MB），sha256 见同目录 `SIM8_final_2026-12-09.tar.gz.sha256`。
- 结果目录：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/closed_loop/{N,K,K2}_{base,sim8c}`、`.../loop8/{L8_sim8_r2,L8K_sim8_r2}`、历史臂与失败臂保留原名。
- 构建溯源：`SIM-8/build_provenance/validated_0427/`。
- 诊断实验保留：`SIM-8/closed_loop/N_diag`（含 `[SIM8_EV]/[SIM8_DEC]/[SIM8_SKIP]` stderr，用于解释唯一 hold 帧；二进制已还原为验证版本）。
- 本地提交：`2bde3c3`（未 push）；补丁见归档 `commit_2bde3c3.patch`。
- 文档哈希：设计 `964625b5…`，评审 `33019b50…`；本文哈希见归档清单 `ARCHIVE.md`。
