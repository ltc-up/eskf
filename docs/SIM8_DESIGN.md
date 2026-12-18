# SIM-8 设计（v4）：短时速度故障与预测漂移下的可信 LiDAR 恢复

> 版本：v4，2026-12-09。v1 经独立评审为 **REVISE**；v2 修复第一轮 B-0–B-5 后又经第二轮评审为 **REVISE**（`docs/SIM8_REVIEW.md` §7–§10），v3 修复 R2-1–R2-7：shadow raw tap、`d_P_rem`、C1c 双触发、base-R NIS、`corr_total` 上限、E3c 判据与 fitness 旁路激活。第三轮评审（`docs/SIM8_REVIEW.md` §11–§15）为 **REVISE**；v3 已修复 B3-1–B3-3 与 N3-1–N3-4。第四轮评审（`docs/SIM8_REVIEW.md` §16）为新会话 **REVISE**；v4 修复 B4-1/B4-2：`d_P_init` 改为固定 0.5 s 回溯窗口（与 `r_xy` 同一时间基，包含检测延迟内漂移），`fallback=false` 在 OPTICAL_FAULT 下同时 veto Kistler 与 Wheel（纯 IMU 臂可达）；并落实 N4-1–N4-4：shadow 去重键与派发时点、`sim7_quality_reject` 与 const `evaluate()` 的互斥、`base_nis` 与逐通道 monitor 的语义区分、E0 以 `update` 内部线性化为准。v1 的“NIS 触发 + 单次 1.9 m 先验膨胀”已撤回；v4 以“三路短时运动增量 + 速度源抑制/回退 + 逐帧限幅的预测侧修正”为核心。未改动 NDT-OMP 前端、ESKF 15D 状态定义和 Joseph 更新。

## 0. 阅读约定

- `[K]`：本设计固定的工程常量；在 E0/E1 正常数据上验证零误触发后不再按异常结果回调。
- `[M]`：必须由数据/实验回答的量；回答前不得写成既成事实。
- `[A]`：未验证假设，集中在 §14.4。
- 所有在线判据只使用传感器消息、滤波器内部状态与前端元数据；GT 只用于离线注入设计、评分和事后审计。
- “恢复”只指**有独立速度证据支持、方向可归因、幅度有界**的短时修正；不指绝对地图分支重定位。

---

## 1. 背景、范围与问题映射

### 1.1 两个待解决问题

在现有单一 15D ESKF（`[dp,dv,dtheta,dbg,dba]`）下：

1. **正确 NDT 被错误压制**：NDT 位姿本身正确，但 fitness、观测协方差、innovation/monitor、固定参考门或物理门中的某一项异常，导致该帧被降权或拒绝；连续拒绝会使 Seed 漂移并反过来破坏前端。
2. **预测短时漂移**：错误速度观测（Kistler/Wheel 零速、卡死、短时偏差）或短时预测误差使 ESKF 偏离；此时 NDT 仍可能正确，需要用可信观测把状态拉回，同时不能把稳定的错误 NDT 绝对偏移当成“恢复”。

### 1.2 范围与边界

- 前端 NDT-OMP 的配准、地图、Seed 生成逻辑**不改**；不做 NDT/GICP 精度、捕获范围、多 Seed、BBS、全局重定位、双 ESKF 研究。
- 主案例为 **0.5–2 s** 短异常；5 s 只在证据充分时研究；SIM-7 的 20 s 连续拒绝与 +3 m/s 严重故障只作极端边界，用于验证“不冒险”。
- 不追求绝对位置正确性证明；稳定的常量绝对偏移（相对运动完全合理）在单路 NDT + 速度源条件下**不可辨识**，必须允许 AMBIGUOUS。
- 默认关闭；`sim8.enable=false` 时逐位不变。

### 1.3 与 SIM-5B/6B/7 的关系

- 复用 SIM-5B 的 `reliability_first_low_speed` 作为**对照臂**，不把它当默认修复。
- 复用 SIM-6B 的固定观测回放、公共 GT 网格和 monitor 语义；不复活 SIM-6B 的 latch/downweight 参数扫描。
- 复用 SIM-7 的证据纪律：质量拒绝只模拟后端机制；稳定 +1 m 绝对偏移是必须拒绝的反例；闭环库来源必须断言。
- SIM-7 已证明：单路 NDT 的“相对运动一致”不能证明绝对分支；因此本设计不把相对运动用于绝对重接纳，只用于**源归因**和**短时漂移修正**。

### 1.4 候选阶梯（详见 §15）

| 阶梯 | 内容 | 目标 |
|---|---|---|
| C0 | 监督器骨架 + 诊断 + 关闭态守卫 | 建立证据、零误触发 |
| C1 | 观测侧机械修复：哨兵协方差、monitor 过度抑制、fitness 诊断化 | 问题 1 |
| V1 | 速度源零速/卡死/短时偏差的**预融合抑制**，可选 wheel 回退 | 问题 2 的预防 |
| C2 | 已发生短时漂移的**有界、逐帧限幅**预测侧修正 | 问题 2 的纠正 |
| C3 | yaw 修正、跨源永久切换、5 s 边界 | 研究，不默认 |

---

## 2. 证据包、独立性与可辨识性

### 2.1 数据窗口

正常设计窗口：SIM-1 固定输出 `output_0.mcap` 的 bag 相对 [20,200] s，n=1748 个 NDT 帧；Bosch IMU、Kistler、Wheel 同步。统计文件：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/scores/normal_quality_motion_design_window.json`。实车只读锚点：`/media/ltc/T7/loop7_loc`、`loop8_loc`。

### 2.2 注册内部质量：单标量、弱判别、只作诊断

正常窗口：fitness 可用率 100%，`matcher_valid`/`converged` 100%，correspondences 可用率 0%；fitness n=1748，mean 0.12820，std 0.07033，P50 0.11486，P90 0.14782，P95 0.17273，P99 0.51515，max 0.96222；fitness 与 score 逐字节相同；manager 绝对阈值 4/10 触发率 0%。2026-12-09 另测 100 帧相对 z：正常段 44 帧 z>6、31 帧 z>9、11/3 个 episode，说明相对统计在正常数据上也会报警，不能作为质量门。

结论：fitness 不是本系统可用的独立故障判别量。**SIM-8 不新增任何 fitness 拒绝门**；fitness 只记录，供事后审计。若生产 `fitness_backend` 已把正确帧判为 Suspect，C1 只在“运动一致 + yaw 门 + 残差有界”时允许旁路该 fitness 判定（§7.4），而不是把 fitness 异常本身当成拒绝理由。

### 2.3 短时运动残差：本设计的主证据

NDT 相邻帧相对运动与速度参考的残差（短区间 0.05–0.15 s，n=1697；中区间 0.15–0.35 s，n=1738）：

| 区间 | x mean / std (m) | y mean / std (m) | yaw mean / std (rad) |
|---|---:|---:|---:|
| 短 0.05–0.15 s | −0.00114 / 0.06064 | −0.02166 / 0.06474 | 3.0e−6 / 4.49e−4 |
| 中 0.15–0.35 s | −0.00048 / 0.06553 | −0.04307 / 0.12855 | 7.7e−6 / 5.08e−4 |

- 区间内存在非零均值（尤其 y），因此 v4 使用**去均值残差** `e_a − mean_a(dt_class)` 后再做阈值判定；均值作为固定标定表写入配置，不从故障数据在线估计。
- 不使用 5–15 m/s 小样本 bin 的单独 σ；使用上表的整体 σ（更保守），避免 N-5 的样本量与偏置问题。
- 10 Hz 仿真无 floor：4σ（`k_motion=4.0 [K]`）在短区间 x/y 约为 0.24/0.26 m，+1 m/s 需约 0.25–0.3 s 才被单区间运动证据稳定检出。19.3 Hz 实车加 0.10 m floor 后 4σ=0.40 m，而 `dt≤0.35 s` 内 +1 m/s 最多 0.35 m，单区间无法归因；实车改用 §4.3 的 0.5 s 端点窗口（+1 m/s→0.5 m>0.40 m）。**速度窗口/零速规则始终是更快的通道**，运动证据用于确认方向与源归因。
- dt>0.35 s（正常 max 0.30 s）时运动证据置 UNKNOWN，不参与判定。
- 上述 σ 来自 SIM-1 10 Hz；2026-12-09 对 Loop8 19.3 Hz 实测（`SIM-8/scores/sim8_design_validation.md`）显示每帧运动差分噪声存在约 0.10 m 的与 dt 无关下限，故 §4.3 取 `σ_x/y(dt)=max(σ_table(dt), sigma_floor_m)`，仿真 0、实车 0.10 m（A6）。不把 10 Hz 的 σ 直接缩放到 20 Hz。

### 2.4 Kistler 与 Wheel 的正常分歧

n=17999 配对：Kistler−Wheel vx 均值 +0.06294，std 0.24276，P95 0.44986，P99 0.65656，|diff| P99 1.0158，>0.5 m/s 占 5.58%；Wheel<0.1 且 Kistler>0.5 为 0.00%。

结论：逐样本差分不可判；0.5 s 窗口均值可弱仲裁，但**不是白噪声平均**。2026-12-09 实测（`SIM-8/scores/sim8_design_validation.md`）：

- SIM-1 10 Hz：逐帧 `d=vx_k−vx_w` std 0.245 m/s，lag-1 ρ=0.96，0.5 s 窗口均值 std 0.239，`N_eff≈1.05`；`|mean|>0.30` 占 10%。
- Loop8 20 Hz 行驶段：逐帧 std 0.425，窗口均值 std 0.145，`N_eff≈8.6`；`>0.30` 占 15%。

因此原 0.30 m/s 门实测仅 1.26σ（SIM-1），0.35 m/s 也仅约 1.5σ，会大量误报。v4 固定为 **0.60 m/s [K]**（SIM-1 窗口均值 std 0.239 → 2.5σ；Loop8 std 0.145 → 4.1σ），并要求最近 **3/4** 个 NDT 帧持续。+1 m/s 故障在窗口均值上对应 SIM-1 约 4.2σ、Loop8 约 6.9σ；识别延迟主要由 0.5 s 窗口填充决定，约 0.6–0.8 s。注意 SIM-1 10 Hz 的差分自相关很强，0.60 m/s 在正常数据上仍有约 1% 量级的窗口越限率，因此 V1 必须同时满足 NDT 运动方向一致与 Wheel 交叉，且正常误抑制率列入 E1 实测，不允许把 2.5σ 当作稀有事件。Wheel 参考的 MA5 噪声实测 SIM-1 0.072、Loop8 0.113 m/s，不与 Kistler 参考混用。

### 2.5 信息源独立性矩阵

| 证据 | 与预测共享 | 与 NDT 共享 | 可用于源归因 | 可用于绝对位置 |
|---|---|---|---|---|
| NDT 相对运动 | 否（仅时间/车体运动） | 是（自身） | 是（需外部参考） | 否 |
| Kistler vx/vy | 否（仅被融合时进入预测） | 否 | 是（与 Wheel 交叉） | 否 |
| Wheel vx | 否 | 否 | 是（与 Kistler 交叉） | 否 |
| Bosch IMU | **是**（预测核心） | 否 | 否 | 否 |
| NIS/innovation | 是（依赖 P/R） | 是（依赖 R） | **否**（循环） | 否 |
| fitness/协方差 | 否 | 是（注册内部） | 弱 | 否 |

### 2.6 可辨识性命题

- **P1（绝对偏移不可辨识）**：单路 NDT + 速度源只能观测短时相对运动；稳定常量绝对偏移与正确轨迹具有相同相对运动。任何“相对运动一致”都不足以证明绝对分支正确。
- **P2（速度故障可归因）**：若两路速度源在 0.5 s 窗口内分歧，且 NDT 相对运动只与其中一路一致，则可把另一路判为异类；这是**源归因**，不是绝对位置证明。若故障源不是当前融合源，则不产生预测漂移，只监视，不进入 C2。
- **P3（预测漂移可修）**：若 NDT 相对运动与可信速度参考一致，而 ESKF 预测运动与同一参考不一致，且绝对残差的方向/幅度与积分预测漂移一致，则预测侧是可归因的；修正只沿该方向、幅度有界。
- **P4（共享信息不独立）**：Kistler、Wheel、IMU 都受车体运动/滑移/安装影响；不得把三者当独立观测重复更新，也不得用“多数票”证明绝对正确。
- **P5（偏移+漂移同时发生不可辨识）**：稳定绝对偏移与同时发生的预测漂移在单路 NDT 下不可分离；若残差幅度不能被预测漂移解释（`| ||r||−||d_P|| |` 超限），必须 AMBIGUOUS。
- **P6（横向不可观测）**：Wheel 只有 vx；Kistler 故障时没有独立 vy 参考。C2 只修纵向（body x）；y-only 故障一律 AMBIGUOUS。

---

## 3. 文献机制映射与取舍

- **Lee et al., T-IV 2024/2026**：CTRV EKF + 可信度 `Δ=(x_{t-1}−y)^TΣ^{-1}(x_{t-1}−y)`，sigmoid 权重，四情形选择，恢复靠 GPS/scan-match 重播种。其可信度只用预测与观测的创新，属于**循环证据**；`ε=0.2 m`、`δ=5.0 m` 量纲不一致；没有 R/P 自适应、NIS 或状态重置的可复现公式。本设计只借“可信度要显式表达、不可辨识时保持保守”的思想，**不照搬公式**。
- **FAR-LIO**：9 状态 EKF；“Mahalanobis outlier rejection”实为带 `outlier_bound_` 的残差软饱和；LiDAR 位姿协方差常量下限；R 斜坡 0.60 上限/0.0015 每步（约 4 s）；只有平均位置方差 <0.05 才进入状态机恢复；硬输入门。其 R 斜坡与“方差小才恢复”不适合本系统（固定 R=0.25 无 headroom；恢复条件会与漂移方向相反）。本设计不采用其常量协方差/斜坡作为默认。
- **Berman PLANS 2014 / Sinopoli TAC 2004 / Duenas Arana IJRR 2020**：支持“检测—隔离—再入”而非永久拒绝；但单路 NDT 没有地标冗余，丢包有界性不能直接给出统一安全中断时长。v4 因此把“再入”限定为有独立速度证据的短时修正。
- **结论**：非循环证据只有三类——注册内部质量（弱）、短时运动一致性（强相对、弱绝对）、时间持续性（鲁棒性）。v4 以短时运动一致性为主，速度交叉为源归因，NIS/fitness 只作门控/诊断。

---

## 4. 数学模型

### 4.1 状态与误差

沿用现有 15D 右误差 ESKF：`x=[p,v,R,bg,ba]`，误差切空间顺序 `[dp,dv,dtheta,dbg,dba]`；`inject()` 加 dp/dv、右乘 so3Exp(dtheta)、加零偏。本文所有位置增量都在 map 系，速度在 body 系，旋转用 `R(ψ)` 表示 yaw。

### 4.2 LiDAR 观测模型（不改）

`z=[p_base, R_base]`，残差：

```text
r_p = z.p_base − (p − R·lever)
r_θ = Log(R^T · z.R_base)
H_p = [I, 0, R·skew(lever), 0, 0]
H_θ = [0, 0, I, 0, 0]
R_L = diag(0.25·I3, (1°)²·I3)
```

物理门 5 m/5°，NIS 门 22.457744，Joseph 更新；姿态/陀螺/加计修正上限不变，位置无上限（因此 C2 必须自己限幅，§4.6）。

### 4.3 三路短时运动增量

对相邻 NDT 帧 i,j（`dt=t_j−t_i∈(0,0.35]`），定义 map 系位移：

```text
Δp_L = p_L(t_j) − p_L(t_i)                     // NDT 自身
Δp_O = ∫ R(ψ) v_opt dt                         // Kistler
Δp_W = ∫ R(ψ) [v_wheel, 0]^T dt                // Wheel，仅 body x
Δp_E = p_prior(t_j) − p_prior(t_i)              // ESKF 上一帧 NDT 后的先验位移
```

其中 `p_prior(t_j)` 是当前 LiDAR 更新**之前**的滤波器位置，包含 IMU 传播和区间内的速度更新；`ψ` 用滤波器当前 yaw（yaw 误差由 `|r_ψ|≤1°` 单独门控；短区间旋转误差对位移的影响 <2%）。

残差：

```text
e_L^O = Δp_L − Δp_O − μ_O(dt)      e_L^W = Δp_L − Δp_W − μ_W(dt)
e_E^O = Δp_E − Δp_O − μ_O(dt)      e_E^W = Δp_E − Δp_W − μ_W(dt)
```

`μ(dt)` 是 §2.3 的固定去均值表（短/中区间，x/y 各自）。`motion_ok(e)` 按轴判定：

```text
|e_x| ≤ k_motion σ_x(dt),  |e_y| ≤ k_motion σ_y(dt)
k_motion = 4.0 [K]
σ_short = (0.06064, 0.06474) m,  σ_medium = (0.06553, 0.12855) m
σ_x/y(dt) = max(σ_table(dt), sigma_floor_m)
```

- `dt≤0.15` 用短区间 σ；`0.15<dt≤0.35` 用中区间 σ；`dt>0.35` → UNKNOWN。
- `sigma_floor_m=0.0`（10 Hz 仿真）或 `0.10 m`（19.3 Hz 实车，A6 实测帧间注册噪声约 0.10 m 且近似与 dt 无关）。按 dt 缩小 σ 会低估实车噪声；仿真仍用实测表。
- 持续性：`motion_ok` 需最近 2/3 帧成立（`persistence_n=2, m=3 [K]`）；单帧不改变状态。
- y 向只用于源归因/诊断；C2 不修 y（P6）。

**0.5 s 端点窗口运动残差（19.3 Hz 源归因必需）**：单区间 4σ 在实车 `sigma_floor_m=0.10` 下为 0.40 m，而 +1 m/s 在最大 `dt=0.35 s` 内最多只产生 0.35 m；因此 19.3 Hz 下不能用单区间 `motion_ok` 做源归因。另定义端点窗口：

```text
Δp_L^map(W) = p_L(t_k) − p_L(t_k−0.5 s)
Δp_ref^map(W) = ∫ R(ψ) v_ref dt
e_long^ref(W) = u_mid · [Δp_L^map(W) − Δp_ref^map(W)],  u_mid = R(ψ_mid)·e_x

window_long_ok(ref) ⇔ |e_long^ref(W)| ≤ motion_window_tol_m = 0.40 m
```

`ref` 可取 Kistler、Wheel，或 AGREE 时的两源均值 `cons`（`v_cons=(v_opt+v_wheel)/2`）。要求实际窗口跨度 0.45–0.55 s 且窗口内每帧 `dt≤0.35 s`，否则 UNKNOWN。`p_L` 用**原始 NDT 位姿**（不取 ESKF 后验），窗口不依赖预测；端点法噪声只含两端位姿误差（19.3 Hz 实测约 √2·0.075≈0.11 m），不随帧数增长；+1 m/s 在 0.5 s 产生 0.5 m，约为 3.6σ。10 Hz 同样适用（端点噪声约 0.065 m），但 10 Hz 仍保留单区间门用于 NDT 自身质量判定。该窗口量只用于 §6.2 源归因与 §5.1 的预测漂移判定，不替换 `motion_ok` 的 NDT 跳变判定。

### 4.4 速度交叉统计

只对 **body x** 定义 0.5 s 窗口均值：

```text
μ_x = mean_{k∈W}(v_opt,x,k − v_wheel,k)
```

`μ_y` 无 Wheel 对照，**不定义**；y-only 故障不进入 C2。判据：

```text
|μ_x| > 0.60 m/s [K]，且最近 3/4 个 NDT 帧持续
```

零速/卡死（逐样本 + dwell）：

```text
|v_opt| < 0.05 ∧ |v_wheel| > 0.5 持续 0.5 s → OPTICAL_STUCK
|v_wheel| < 0.05 ∧ |v_opt| > 0.5 持续 0.5 s → WHEEL_STUCK
```

正常数据中该组合 0.00%；dwell 0.5 s 是固定门，不以异常结果回调。若 0.5 s 故障在检测完成前已结束，按 N-10 记为“基线安全”，不计入 V1/C2 恢复统计。

### 4.5 预测漂移与方向归因

以当前帧 `t_k` 为终点、`W_P=[t_k−window_s, t_k]`（`window_s=sim8.motion.window_s=0.5 s`）为**固定回溯窗口**，用 ESKF 先验轨迹与可信速度积分计算位移差：

```text
t_ref      = 最近一个 stamp ≤ t_k−window_s 的 NDT 帧（容差 max_dt_s；否则 UNKNOWN）
Δp_E^W     = p_E(t_k) − p_E(t_ref)          // p_E 取该 NDT 帧处理后的 ESKF 位置（被 hold 时为传播后、未更新）
Δp_trust^W = ∫_{t_ref}^{t_k} R(ψ) v_trust dt
d_P_window = Δp_E^W − Δp_trust^W
```

`p_E` 由监督器的 32 项 ESKF 位姿环提供（每 NDT 帧处理完写入；入口帧 `p_E(t_k)` 取该帧更新前的先验，与 `r_xy=z−pred` 同一时间基）。`Δp_trust^W` 用该窗口内可信速度样本的梯形积分与 yaw 环中点旋转。`v_trust` 取入口时分类对应的源并覆盖整个窗口；若窗口内 **`v_trust` 的来源发生翻转**（如 AGREE↔单一源），幅度一致性下降，按 AMBIGUOUS 处理，不冒险修正；同一分类内的正常数值过渡（两源均值随样本变化）不受此限。

**入口锚定**：Watching 中每个 ρ_P=SUSPECT 的帧都重算 `d_P_window`；**首次同时满足 Watching→Recovering 全部守卫**（ρ_L=GOOD、干预带、归因、2/3）的那一帧，取 `d_P_init = d_P_window` 并冻结用于本次归因。未满足时**不冻结**，下一帧重算（避免在干预带下界之下锁定过小的 `d_P_init` 而永远无法进入）。进入 Recovering/Confirming 后不再改变 `d_P_init`。这不是“从故障起点逐帧累加”，而是“从当前时刻回看固定 0.5 s 的 ESKF−trust 位移差”，因此与 `r_xy` 的时间基一致，且**包含检测延迟内已累积的漂移**（B4-1）。

- 若 NDT 在该窗口内持续正常融合并纠正位置，`d_P_window` 只剩单帧量级（<0.4 m），不满足干预带，C2 不动作；此时不存在可观漂移，是正确的 no-op。
- 只有 NDT 因观测侧异常被 hold/降权（或融合增益很小）时，位移差才累积到干预带；这正是 C1+C2 的联合场景。§4.7 的数值例以此为前提。
- 若 `t_ref` 缺失（epoch 初、长间隔、无足够历史），ρ_P 记 UNKNOWN，不进入 C2。

回到 Tracking 后，下一帧按窗口重新计算；`d_P_init`、`d_P_rem`、`corr_total` 清零。

> 记法：下文归因/准入语境中的 `d_P` 是泛指——入口帧取 `d_P_window`（即 `d_P_init`），修正过程取 `d_P_rem`；不再使用“逐帧累加的 d_P”。

**剩余漂移**：C2 每帧把状态拉向 trust，当前残差不再等于初始 `d_P_window`。因此定义：

```text
d_P_rem = d_P_init + Σ Δp_C2
Δp_C2 = p_post − p_prior          // 该 C2 帧 Joseph 更新造成的实际位置变化
```

- **入口**（Watching→Recovering）只用 `d_P_init` 做 P5 幅度/方向/横向归因；
- **Recovering/Confirming** 内的残差解释、方向和停止判据用 `d_P_rem`；方向仍可用 `d_P_init` 的符号，幅度用 `d_P_rem`；
- C1c 在 Recovering/Confirming 期间**禁用**（C2 已接管该次修正，避免用冻结 d_P 把正在缩小的残差再次 hold）。


`trust` 的选择：

| 仲裁 | `v_trust` | 说明 |
|---|---|---|
| AGREE（两源一致） | 两源均值 | 预测漂移归因于 ESKF/IMU 短时误差 |
| OPTICAL_FAULT | Wheel vx | Kistler 故障；y 参考缺失 |
| WHEEL_FAULT | Kistler vx/vy | Wheel 故障；y 仅 Kistler 单源，不修 y |
| AMBIGUOUS / 单源 | 无 | 不进入 C2 |

归因检验（全部满足）：

```text
||r_xy|| ≤ 2.0 m
motion_window_tol_m ≤ ||d_P_init|| ≤ 2.0 m
cos∠(r_xy, −d_P_init) ≥ 0.80
||r_xy − (r_xy·d_P_init/||d_P_init||²)d_P_init|| ≤ 0.50 m
| ||r_xy|| − ||d_P_init|| | ≤ 0.50 m     // P5：仅入口检查一次
|r_ψ| ≤ 1.0°
|d_P_init · e_y(body)| ≤ 0.30 m          // P6：横向漂移不可归因
|d_P_init · u_body| ≥ 0.80·||d_P_init||   // P6：纵向必须占优，否则 AMBIGUOUS
```

`e_y(body)` 是车体横向单位向量；最后一条把修正限制在纵向。任一不满足 → AMBIGUOUS（只记录，不动作）。

### 4.6 逐帧限幅的有界先验修正

C2 **不覆盖状态、不改 R、不改观测模型**，只在已归因的纵向方向上膨胀先验，让同一个 Joseph 更新拉回；但每次修正必须限幅：

```text
u_body = R(ψ)·[1,0]^T                         // 车体纵向在 map 系
u = sign(d_P·u_body)·u_body                   // 膨胀轴；u u^T 与符号无关
p_u = u^T P_pp u
r_u = u^T R_pp u                              // 实际 base R 的纵向方差，不写死 0.25
r_long_abs = |r_xy·u|                         // 创新幅值；r=z−pred 与 d_P 反向，不能直接取 r_xy·u
c_max = min(0.30 m, 3.0 m/s · dt) [K]         // 10 Hz:0.30 m; 19.3 Hz:0.155 m
β = c_max·r_u / (r_long_abs − c_max) − p_u    // 仅当 r_long_abs > c_max
β = clamp(β, 0, β_max), β_max = 4.0 m² [K]
```

- 若 `r_long_abs ≤ c_max`，β=0，不做膨胀（正常更新即可）；若 `β<0`，β=0。
- 符号自检：修正后必须满足 `Δp_C2·d_P_init < 0`（状态向 trust 而非远离 trust 移动）；否则视为实现错误，回滚并记 `SIM8_SIGN_ERROR`，不得静默接受。
- `P ← P + β u u^T`，随后照常 Joseph 更新（可用 base R；必要时绕过 monitor ×25，§7.3）。
- 更新后检查实际位置变化 `||Δp_C2||`；若 `>1.05·c_max`，整体回滚并令 `β←β/2` 重试，最多 3 次；仍超限则本帧不修正（`SIM8_LIMIT_RETRY_FAILED`）。
- 单次恢复累计 `corr_total = Σ||Δp_C2||` 上限 `corr_max_m=2.0 m [K]`；达到上限立即停止并转 AMBIGUOUS，不依赖“1.0 s × c_max”的隐含上界。
- 每帧最多 `c_max`；在归因持续期间逐帧重复，直到 `||r_xy||≤c_max` 或达到 `max_recovery_s=1.0 s [K]`。总修正不超过 `||d_P||≤2.0 m`。
- 这是**有界 fading 修正**，不是校准后的后验协方差；`P` 经 Joseph 收缩，离线用 NEES（有 GT 的仿真段）检查一致性。若一致性失败，C2 默认关闭并记录。

**单帧最大修正**：`c_max` 由构造保证，不再使用 v1 的 1.88 m 一阶估计；真实 `P` 含交叉项时由更新后检查兜底（N-4）。

### 4.7 数值示例（+1 m/s 持续 2 s）

- Kistler vx 偏高 1.0 m/s，Wheel 正确，NDT 正确；0.5 s 窗口 μ=1.0>0.60，3/4 帧确认 → OPTICAL_FAULT，`v_trust=Wheel`。
- 检测延迟约 0.6–0.8 s。此窗口内若 NDT 仍按 base R 融合，位置增益有限（`calibrated_fixed` 下 R=0.25，单帧增益小于 1），1 m/s 的预测偏置只能被部分吸收，位置滞后从 0 渐增；固定回溯窗口测得滞后增量约 0.5 m，故 `d_P_init≈0.5 m`。若同时存在观测侧异常（Sentinel/monitor）使 NDT 被 C1 hold/降权，窗口位移差同样累积到约 0.5 m。当前帧 NDT 创新 `r≈−0.7 m`（滞后全量略大于窗口增量），`|0.7−0.5|=0.2≤0.50`，幅度一致，归因通过；`r_long_abs=|r_xy·u|≈0.7 m`，`β>0`，修正方向满足 `Δp_C2·d_P<0`。
- c_max=0.30 m；第 1 帧修正 ≤0.30 m，随后逐帧拉回；约 3 帧后残差 ≤0.30 m。
- 同时抑制 Kistler（0.5 s 可再生，最多 2.0 s）；若 `fallback=true` 且 Wheel 可用，回退 Wheel；`fallback=false` 时 Kistler 与 Wheel 同时 veto，纯 IMU 预测，状态明确标注。
- 故障结束后释放抑制；Confirming 2 帧后回 Tracking。总输出跳变 ≤0.30 m/帧。

---

## 5. 决策逻辑与状态机

### 5.1 两条可信度（与 v1 不同：不使用 NIS/ fitness 作归因）

`ρ_L ∈ {GOOD, SUSPECT, UNKNOWN}`：

```text
GOOD ⇔ matcher_valid ∧ converged
      ∧ (协方差有效 ∨ 哨兵已被合格替换)
      ∧ |r_ψ| ≤ 1.0°
      ∧ motion_ok(e_L^trust) 最近 2/3 帧
SUSPECT ⇔ 运动与两个参考都不一致 ∨ |r_ψ|>1.0° ∨ 协方差不可修复
UNKNOWN ⇔ dt>0.35 ∨ 无可用参考 ∨ 证据不足
```

fitness **不进入** ρ_L；高 fitness 的正确帧不会因 fitness 本身被降为 SUSPECT。

`ρ_P ∈ {GOOD, SUSPECT, UNKNOWN}`：

```text
SUSPECT ⇔ 唯一速度故障（OPTICAL_FAULT/WHEEL_FAULT）
        ∨ (AGREE ∧ window_long_ok(e_L^cons)
           ∧ ||d_P_window||≥motion_window_tol_m ∧ ||d_P_window||≤2.0)
GOOD    ⇔ 无上述证据
UNKNOWN ⇔ 单源/两假设都匹配或都不匹配/故障源≠融合源
```

“monitor 降权/拒绝”只是**共现条件**，不是 ρ_P 的独立证据；它用于决定 C1 是否旁路，不用于归因。

### 5.2 四象限

| ρ_L | ρ_P | 动作 |
|---|---|---|
| GOOD | GOOD | 基线；若仅观测侧机械异常，走 C1 |
| GOOD | SUSPECT | V1 抑制故障源 + C2 逐帧限幅修正；失败→AMBIGUOUS |
| SUSPECT | GOOD | 基线降权/拒绝（monitor 原语义） |
| SUSPECT | SUSPECT | AMBIGUOUS，不动作 |
| UNKNOWN | 任意 | 不动作（证据不足） |

### 5.3 状态机（时间驱动，非帧数驱动）

```text
Tracking ──(ρ_P=SUSPECT 连续 1 帧)──▶ Watching
Watching ──(ρ_L=GOOD ∧ 干预带 ∧ 归因 2/3)──▶ Recovering
Watching ──(ρ_P 恢复/超时 T_watch=3.0 s)──▶ Tracking
Recovering ──(抑制故障源；逐帧修正)──▶ Recovering
Recovering ──(||r||≤c_max ∧ 连续 2 帧接纳)──▶ Confirming
Recovering ──(归因失败/超时 1.0 s/超界)──▶ Ambiguous
Confirming ──(2 帧 motion-consistent ∧ 原 NIS≤soft_nis)──▶ Tracking
Confirming ──(失败)──▶ Ambiguous
Ambiguous ──(5 s 干净帧 或 外部重定位)──▶ Tracking
任意 ──(sim8.enable=false)──▶ Tracking（no-op）
```

| 转移 | 守卫 | 动作 |
|---|---|---|
| Tracking→Watching | ρ_P=SUSPECT 1 帧 | 记录 epoch，不改状态 |
| Watching→Recovering | ρ_L=GOOD ∧ `min_dp_m=0.40≤||d_P_window||≤2.0` ∧ `||r||≤2.0` ∧ 归因 ∧ 2/3 | 记录 `d_P_init=d_P_window` 并冻结；开始抑制；计算首帧 β |
| Recovering→Recovering | 归因仍成立，`||r||>c_max` | 逐帧 β，总时长 ≤1.0 s |
| Recovering→Confirming | `||r||≤c_max` ∧ 连续 2 帧 NDT 接纳 | 停止修正；保持抑制至确认 |
| Confirming→Tracking | 2 帧 motion-consistent ∧ base-NIS≤soft_nis | 释放抑制，清 epoch |
| Confirming→Ambiguous | 任一失败 | 回滚本帧试探；记录原因 |
| Ambiguous→Tracking | 5 s 无故障 ∧ NDT 连续合格 | 清 epoch |

`soft_nis=6.0 [K]` 是 SIM-8 自己的释放门，显著低于 22.457744；**不**与全局 NIS 门混用。`needs_recovery` 这一 v1 名称被删除；v4 使用**干预带**：基线仍 usable 但预测在漂，正是要干预的对象；若基线已因 NIS>22.46/物理门拒绝，且 `||r||>2.0`，直接 AMBIGUOUS。

### 5.4 关闭态逐位不变

- `sim8.enable=false`：不调用 `evaluate()`、不读 `sim8_state`、不改 P/R/monitor；`DelayedReplay::step` 走原分支。
- gtest 对“关闭”与“基线”逐事件比较 `UpdateResult`、`Estimate`（含协方差，0 容差）、`LidarObservationManager::State`；trace 用 canonical 序列化（§12.4）比较 sha256。
- `diagnostics_only=true` 仅在 `enable=true` 时生效：只记录、不动作；`enable=false` 时该键无意义。

---

## 6. 速度源保护与仲裁

### 6.1 输入

| 源 | 话题 | 有效性 | 提供 |
|---|---|---|---|
| Kistler | `/sensor/kistler/measurement` + `/status` | 现有运动门 `stst==0`（**非健康判据**） | body vx,vy |
| Wheel | `/vehicle/eav26_bsu/wheels_speed` | 有限、非负 | 后轮 vx |
| Bosch IMU | `/sensor/bosch/imu` | 有限 | ωz、加速度（与预测共享） |

`stst` 语义已用 T7 数据核实（2026-12-09）：Loop7 行驶 300 s 的 `stst` 全为 0，停放窗口以 1 为主；它是车辆运动/静止状态位，不是传感器健康位。卡死或零输出的 Kistler 仍可能报 `stst==0`，因此 V1 不把 `stst` 当故障判据，只把它作为现有有效性门，故障判别必须依赖零速/跨源/NDT 运动。

### 6.2 仲裁输出

| 输出 | 条件 | 动作 |
|---|---|---|
| AGREE | `|μ_x|≤0.60`，双源有效 | `v_trust`=均值；正常融合 |
| OPTICAL_STUCK / OUTLIER | 零速规则，或 `|μ_x|>0.60` 且 NDT 匹配 Wheel | 抑制 Kistler；`v_trust`=Wheel |
| WHEEL_STUCK / OUTLIER | 对称规则，且 NDT 匹配 Kistler | 抑制 Wheel；`v_trust`=Kistler |
| AMBIGUOUS | 分歧且 NDT 匹配两者/都不匹配 | 不抑制、不修正 |
| SINGLE_SOURCE | 仅一路有效 | 只监视，不进入 C2 |
| FAULT_NOT_FUSED | 故障源不是当前融合源 | 只记录；不抑制、不修正（无漂移） |

“匹配”不再用单区间 4σ，而用 §4.3 的 0.5 s 端点窗口，且**只有对方超差时才算唯一匹配**：

```text
match(Kistler) ⇔ window_long_ok(Kistler) ∧ window_long_fail(Wheel)
match(Wheel)   ⇔ window_long_ok(Wheel)   ∧ window_long_fail(Kistler)
```

其中 `window_long_fail(ref) ≜ ¬window_long_ok(ref)`：窗口 UNKNOWN 按“不 ok”处理，保留旧版“对方无效即匹配”的语义。两源残差都在 0.40 m 内时，无论二者的大小顺序或分离量如何，都不构成故障证据，按 AMBIGUOUS 处理、不抑制；两源都超出时同样 AMBIGUOUS。早期版本用“0.10 m 顺序余量”在两源都有效时选唯一匹配；E5 正常对照臂（无注入，SIM-0 约 30 m/s 直线加速、Kistler 约 2% 偏低）在相对 42.8 s 处把两个容差内的源判成 `OPTICAL_FAULT`，错误抑制 Kistler 1.22 s：`N_sim8` 的 Seed 位置 P99/最大误差为 1.058/1.215 m，基线 `N_base` 为 0.504/0.515 m。改为仅“对方超差”后，`N_sim8b` 无错误抑制（Kistler 融合缺口 0），P99/最大误差回到 0.504/0.515 m。残差排序本身属于幅度比较，不能单独作为故障来源，故删除该分支。+1 m/s 故障（19.3 Hz 窗口残差≈0.5 m、10 Hz 同样 >0.40 m）仍因 Kistler 真实超差而唯一归因。只用于源归因，不用于绝对位置证明。

表中的 `v_trust` 只是监督器/C2 的参考速度，**不改变基线融合源选择**：AGREE 时仍按现有规则以 Kistler 融合并抑制 Wheel，监督器关闭或正常时逐事件与基线一致。

### 6.3 抑制、raw tap 与回退（修复 B-1）

**raw tap（必须先解决检测输入）**：`VelocityInputManager` 在 Kistler 主融合时会在 `processWheel` 内直接吞掉 Wheel，`DelayedReplay::step` 根本收不到该样本；仅在 `step` 里 veto 一个已选中的事件无法恢复检测链。因此：

- `WheelVelocityMeasurement` 与 `OpticalVelocityMeasurement` 增加 `bool supervisor_only=false`（默认 false，既有调用不变）。
- `sim8.enable=true` 时，`StateEstimator::processOptical/processWheel` 在正常 `dispatchVelocity` 之外，**再派发一份同 Header 时间的 shadow 事件**（`supervisor_only=true`），即使该样本已被 `VelocityInputManager` 抑制、或 optical 只选了 y、或 Wheel 被 Kistler 吞掉。shadow 事件只进监督器窗口，不融合、不推进 `lidar_state`、不改变 `Estimate`。
- `DelayedReplay::step` 对 `supervisor_only` 事件：先调用 `sim8_.onOptical/onWheel`，然后立即返回 `SIM8_SHADOW_ONLY`，不进入 Optical/Wheel 的 Joseph 分支，也不参与 `fusion_` 更新。
- **派发时点（N4-1）**：`processWheel` 在 `wheel_suppressed_by_kistler` 时会于 `ingestWheel`/`dispatchVelocity` 之前早退，shadow 事件必须插在**该早退之前**用同一 Header 时间 `replay_.ingest(…, supervisor_only=true)` 提交；`processOptical` 同理在正常派发之前提交。否则被 Kistler 吞掉的 Wheel 样本仍进不了检测链。
- **去重键（N4-1）**：`DelayedReplay::ingest` 的 `DUPLICATE_HEADER_STAMP` 判定必须把 `supervisor_only` 纳入身份键——正常事件与 shadow 事件的 `(stamp, use_x, use_y)` 相同但 `source`/`supervisor_only` 不同，不得互判为重复；只有同一 `(source, stamp, supervisor_only)` 的第二次提交才丢弃。监督器速度窗口再按 `(source, stamp_ns)` 去重，同一物理样本的正常/影子事件只计一次。shadow 事件随 `Snapshot` 回滚/迟到重放，保持确定性。
- 关闭态（`sim8.enable=false`）不派发 shadow 事件，`processWheel` 的早退和现有选择路径逐位不变。

**抑制作用层**：在 `DelayedReplay::step` 的 Optical/Wheel 分支、`josephUpdate` 之前，按 `s.sim8_state.veto_source` 跳过该源（Kistler→Optical 分支），reason `SIM8_SUPPRESSED`；当 `s.sim8_state.suppress_wheel=true` 时 Wheel 分支也跳过，reason `SIM8_SUPPRESSED_WHEEL`；事件仍按时间推进。shadow 分支先于抑制判断处理，因此被抑制样本仍进入检测窗口。

**时长**：`suppress_s=0.5 s [K]` 可再生，连续最多 `suppress_max_s=2.0 s [K]`；归因解除或收到可信源恢复证据时提前释放。若 2.0 s 后故障仍在，释放抑制并转 AMBIGUOUS（不无限抑制）。

**回退（仅 `OPTICAL_FAULT` 适用）**：`fallback=false`（默认）时，抑制期只保留 IMU 传播——**Kistler 与 Wheel 同时 veto**。仅在 `step` 里 skip `veto_source`（Kistler）不够：`processWheel` 的 `kistler_x_fused` 依赖 `fusion_.velocity_stamp_ns`，Kistler 停融合约 100 ms 后该标志变假，wheel 仍会被提交并融合，故“纯 IMU”按原机制不可达（B4-2）。因此 `veto_source=Kistler ∧ fallback=false` 时，`step` 的 Wheel 分支也按 `SIM8_SUPPRESSED_WHEEL` 跳过；shadow 事件仍派发（检测不受影响）。

`fallback=true` 时（仅 `OPTICAL_FAULT`）：

- `StateEstimator::processOptical/processWheel` 读取 `replay_.sim8OpticalVeto()`；
- `processOptical` 在 veto 期间不把 Kistler x 作为融合事件（仍派发 shadow 供检测）；
- `processWheel` 以 `velocity_input_.setOpticalVeto(true)` 让 `ingestWheel` 不再被 `kistler_x_fused` 抑制，提交 Wheel 融合事件；`setOpticalVeto(false)` 恢复原选择；
- veto 状态只影响 `VelocityInputManager` 的源选择，不改变其 100 ms 窗口；所有 supervisor 状态仍在 `Snapshot` 内，迟到重放按事件重算。

`WHEEL_FAULT` 不走 fallback：Kistler 本就是可信主源，抑制 Wheel 即等于“保留 Kistler”，无需额外放行。两条路径分别验证，不得把“纯预测/纯 IMU”表述成“Wheel 参考”。

**冻结**：v4 的 `d_P_init` 是入口帧固定 0.5 s 回溯窗口量（§4.5），一次性取得后冻结，不存在“继续累加”；抑制期间不重算 `d_P_window`，`d_P_rem` 仍按 §4.5 由每帧 `Δp_C2` 更新；两者不是同一量。

**与现有 100 ms 窗口**：抑制不改变正常选择；`fallback=true` 才改变源选择，且只在 veto 期间。`state_estimator` 的 `kistler_x_fused` 仍按实际融合决定 Wheel 抑制。

### 6.4 明确不做

- 不做逐样本差分判据（正常 5.58% 会超 0.5 m/s）。
- 不在正常状态永久切换主融合源；C3 才研究跨源永久切换。
- 不把 Kistler 参考与 ESKF 预测当独立观测重复更新（P4）。
- 不修 y；y-only 故障 AMBIGUOUS（P6）。由于没有 Wheel vy 对照，y-only 故障**不可识别**：监督器只能输出 `SIM8_Y_UNOBSERVABLE` 诊断并保持无动作，不能把它与 NDT y 异常区分。此情形由基线 NIS/物理门处理，不进入 C2。
- 不用 GT/异常标签设阈值。

---

## 7. LiDAR 观测侧（C1）

### 7.1 现有链路（不改）

适配器 → 哨兵协方差检查 → `LidarObservationManager::evaluate/update` → 物理门 → 质量/fitness → NIS → Joseph。`bounded_xy_inflation` 在 base-R NIS 超软阈值时只膨胀 map-XY R，上限 0.25；在 `calibrated_fixed` 下 base R=0.25，无 headroom。

### 7.2 哨兵协方差修复

- `LidarPoseAdapter` 增加 `SentinelPolicy { Reject, SubstituteCalibratedR }`，默认 `Reject`（逐位不变）。
- `SubstituteCalibratedR`：跳过哨兵拒绝，置 `covariance_sentinel=true`，R 用固定 0.25/(1°)²；由回放监督器决定是否准入。
- 准入条件（全部）：matcher_valid ∧ converged、位姿有限、`motion_ok(e_L^trust)` 2/3、`|r_ψ|≤1°`、ρ_P≠AMBIGUOUS。否则 `SIM8_SENTINEL_UNVERIFIED`。
- **实车边界（A3 已核实）**：Loop8 `/localization/ndt_pose` 协方差是真实值，不是未填充哨兵（位置方差 P50 1.20 m²、P99 3.19 m²，yaw P50 0.60 rad²；哨兵占比 0%）。因此实车上 `SubstituteCalibratedR` 不会触发，也不应触发；若强行替换为 0.25 m²/(1°)²，位置方差会**低估约 5×**（1.20/0.25），yaw 方差会**低估约 2×10³×**（0.60/3.0e−4），均属过度信任。实车路径使用实际 R，`SubstituteCalibratedR` 仅用于仿真哨兵实验，并由 `sim8.sentinel_substitute=true`（默认 false）显式开启；实车配置不设置该键。

### 7.3 Monitor 过度抑制修复

- 现状：monitor 可因单帧 delta 锁存并对后续帧 `R×25`，最长 50 帧；原 NIS 已恢复仍被降权。
- **base-R NIS 的定义**：必须用 `d.base_R` 在 monitor 施加 `×25` **之前**计算。`UpdateResult::raw_model_nis` 是 monitor 之后实际 R 的 NIS（`update()` 先把 `full.R=d.R`，触发后 `d.R*=25` 并同步 `full.R`），**不能**用作本条件；`raw_nis` 是 fixed-reference 门的固定 0.25/1° NIS，也不是任意配置下的 base-R NIS。`update()` 新增 `out.base_nis`，在 monitor 块之前用 `full.R=d.base_R` 计算；预览侧用同一公式计算，二者必须一致。`base_nis` 是 6 维一致性的**标量整体判据**，与 monitor 的逐通道 z 统计不是同一量（N4-3）：单通道阶跃可能整体 NIS 仍小，故旁路只用于“整体创新正常”的帧，并以 `motion_ok` 2/3 与质量非 Suspect 兜底；monitor 的逐通道触发/释放照常推进。
- v4：在 `update()` 内、monitor 施加 `d.R *= action_scale` 之前，若 `monitor_faulted` 且 `base_nis ≤ soft_nis=6.0` 且 `motion_ok(e_L^trust)` 2/3 且质量非 Suspect，则**本帧**用 base R（跳过 ×25），monitor 状态照常推进并计入释放证据。
- 该旁路只撤销“原 NIS 已正常”的帧的过度降权，不接受大创新，不触发 P1。`update()` 内部独立复核 `out.base_nis≤soft_nis`；即使调用方传入 `bypass=true`，复核失败也不旁路。
- `bypass_monitor_scaling=true` 同时撤销本帧 `monitor_isolate`（否则 `update` 会在 Joseph 前直接返回）；仅当上述 base-NIS/运动条件全部满足时由监督器传入。monitor 自己的 `monitor_faulted`/isolated/release 计数仍按原逻辑更新，不因旁路而清零；trace 记录 `_SIM8_BYPASS`。
- 实现：`update()` 增加默认 false 的 `bypass_monitor_scaling` 参数；监督器在 `DelayedReplay::step` 中决定。关闭态不传该参数，逐位不变。

### 7.4 Fitness 诊断化（修复 N-11）

- **不新增**相对 fitness 拒绝门；不把 fitness 作为 ρ_L 条件。2026-12-09 审计：正常 SIM-1 数据在现有绝对门 4/10 下 0 触发；100 帧相对 z 在正常段有 31 帧 >9，说明相对阈值不可作质量门（A4）。因此只保留现有 manager 的绝对阈值语义。
- 若现有 `fitness_backend` 已把帧判为 `BACKEND_FITNESS_SUSPECT`，且该帧满足：matcher valid/converged、`motion_ok(e_L^trust)` 2/3、`|r_ψ|≤1°`、`||r_xy||≤2.0`、ρ_P 已知（GOOD 或 SUSPECT），则允许 `update(..., force_usable=true)` 旁路 fitness 质量门，用 base R 更新；否则保持基线拒绝。
- 该旁路不改变 fitness 对 R 的语义（`calibrated_fixed` 下 fitness 本来不改 R），只修复“正确位姿被 fitness 误拒”。
- 高 fitness + 短漂移（ρ_P=SUSPECT）时，fitness 不阻断 C2；这是 v1 §7.4 方向错误的具体修复。

### 7.5 残差—漂移解释门（C1c，修复错误跳变/稳定偏移的“基线会接纳”）

NIS 门在 `S=P+R≈0.26` 时允许单轴 |r|≈2.4 m；因此 1–2 m 的错误 NDT 跳变或稳定偏移会被基线接纳。仅靠 NIS 无法区分“预测漂了”与“观测错了”。C1c 用两个**互相独立**的触发，而不是把 AGREE 的 `d_P` 当作故障证明：

**触发 A（唯一错误源，慢残差）**：

```text
trust_source ∈ {OPTICAL_FAULT→Wheel, WHEEL_FAULT→Kistler}
∧ ||r_xy|| > 0.50 m
∧ d_P 有效
∧ !explanation_ok(d_P)
```

**触发 B（跳变，不依赖 d_P 触发）**：

```text
||r_xy|| > 0.50 m
∧ ( | ||r_k|| − ||r_{k−1}|| | > 0.50 m          // 残差阶跃
    ∨ ( ||e_L^cons|| > 0.50 m ∧ motion_ok(e_E^cons) ) )  // NDT 自身增量与共识矛盾，而预测与共识一致
```

`explanation_ok(d)`：

```text
| ||r_xy|| − ||d|| | ≤ 0.50 m ∧ ||r_xy|| ≥ 0.50·||d||
```

任一触发成立后进入 **residual watch**：

- `d_P` 有效且 `explanation_ok` → 不 hold，交 C2/基线；
- `d_P` 无效或不能解释 → 本帧 hold，reason `SIM8_UNEXPLAINED_RESIDUAL`；
- watch 最长 `hold_max_s=2.0 s [K]`；到期仍不能解释 → AMBIGUOUS（不自动接纳，也不无限 hold）；
- **Recovering/Confirming 期间 C1c 禁用**，由 C2 的 `d_P_rem` 接管；
- hold **不调用** `update()`，不推进 `last_stamp_ns`/phase，不更新 last accepted NDT pose 与 `d_P_window`；本帧仍以“传播后 ESKF 位置”写入位姿环（供后续 `t_ref`；不写 accepted 位姿），只记录诊断和 hold 计数。

**为什么触发 B 不是循环证据**：它比较的是 NDT 相邻帧增量与速度共识，NDT 1–2 m 的单帧跳变远大于正常短区间 σ；而 1 m/s 两源同向偏差在 10 Hz 只造成约 0.1 m 增量差（<4σ≈0.24 m），不会触发。AGREE 的 `d_P` 只用于**释放**（能解释就交给 C2/基线），不用于证明 NDT 错。

**共同模式边界**：若两速度源同向偏差且 NDT 正确，长期残差会增长但单帧增量差通常不触发；本门不会仅凭 AGREE 的 `d_P` 拒绝 NDT。若偏差本身大到单帧增量 >0.50 m（约 >5 m/s@10 Hz），属于严重故障边界，输出 AMBIGUOUS，不声称能区分。E4d 专门覆盖“两源同向 1 m/s + 正确 NDT 0.6 m”反例，要求 0 次 hold。

- 触发 A 的 0.50 m 门约为正常短区间 σ 的 7–8 倍，正常数据零触发；触发 B 的 0.50 m 阶跃门高于任何正常单帧 NDT 运动变化。
- 该门是**观测侧准入**，不改变 R/P，不把 NDT 残差当绝对正确性。
- 默认随 C1 开启（`sim8.residual_gate=true`）；`sim8.residual_gate=false` 可回退基线。参数 `residual_gate_m=0.50`、`residual_gate_ratio=0.50`、`residual_gate_tol_m=0.50`、`jump_min_m=0.50`、`hold_max_s=2.0`。

### 7.6 持续性

所有 GOOD/SUSPECT 判定需最近 2/3 帧一致；单帧不改变状态。持续性只提高鲁棒性，不证明绝对分支。

### 7.7 动作表

| 条件 | 动作 | 改状态 |
|---|---|---|
| 哨兵 + 位姿有效 + 运动一致 + yaw 门 | 替换固定 R，更新 | 是（Joseph） |
| 哨兵 + 运动不一致 | 拒绝 `SIM8_SENTINEL_UNVERIFIED` | 否 |
| monitor 锁存 + base-NIS≤6.0 + 运动一致 | 本帧 base R | 是 |
| fitness Suspect + 运动一致 + 残差≤2.0 | force_usable，base R | 是 |
| `||r_xy||>0.50` ∧ d_P 有效 ∧ 残差不能被 d_P 解释 | hold `SIM8_UNEXPLAINED_RESIDUAL` | 否 |
| ρ_L=SUSPECT | 基线降权/拒绝 | 否/降权 |
| 其余 | 基线 | — |

---

## 8. 预测侧短时修正（C2，修复 B-0/B-2/B-5）

### 8.1 触发（全部满足）

1. `sim8.enable=true` ∧ `sim8.recovery_enable=true`；
2. ρ_L=GOOD；
3. ρ_P=SUSPECT，且仲裁给出唯一错误源（AGREE 的预测漂移或 OPTICAL/WHEEL_FAULT；非 AMBIGUOUS/SINGLE_SOURCE）；
4. **干预带**：`motion_window_tol_m≤||d_P_init||≤2.0 m` ∧ `||r_xy||≤2.0 m` ∧ 基线本帧 usable（或仅 monitor×25/fitness Suspect，且 `out.base_nis≤6.0`）；基线已因 NIS>22.46/物理门拒绝且 `||r||>2.0` 时不进入；0.40 m 是 19.3 Hz 0.5 s 窗口噪声下界，低于它的漂移不可辨识、不修（10 Hz 同值保守）；
5. `|r_ψ|≤1.0°`；
6. 入口归因检验（§4.5）全部通过，含幅度一致性 `| ||r_xy||−||d_P_init|| |≤0.50 m`、横向 `≤0.30 m` 与纵向占优 `|d_P_init·u_body|≥0.80||d_P_init||`；
7. 持续性 2/3；
8. `||d_P_init||` 在 2.0 m 内；超过 → AMBIGUOUS；
9. `|μ_x| ≤ severe_disagree_mps=2.5`；超过 → `SEVERE_DISAGREEMENT`，只允许 V1 抑制，不进入 C2。该门低于 +3 m/s 边界，保证极端故障不被当成可修复漂移；正常分歧门 0.60 m/s 远低于它。

> 与 v1 的关键区别：不再要求“基线会拒绝/降权”。C2 的可用域正是“基线仍接纳但预测在漂”的 0.1–2.0 m 带；若基线已拒绝且残差超 2 m，说明超出有界恢复，直接 AMBIGUOUS。

### 8.2 动作

1. 记录入口帧 `d_P_init=d_P_window`（§4.5）并冻结，初始化 `d_P_rem=d_P_init`、`corr_total=0`；若仲裁为 OPTICAL_FAULT/WHEEL_FAULT，置 `veto_source` 并开始 0.5 s 可再生抑制（§6.3），OPTICAL_FAULT ∧ `fallback=false` 同时置 `suppress_wheel=true`（纯 IMU）；若为 AGREE（预测/IMU 短时漂移），`veto_source=NONE`，只做修正，不抑制任何速度源；
2. 计算 `β`（§4.6；`u` 的符号由 `d_P_init` 固定，`r_long_abs=|r_xy·u|` 为当前残差幅值，`r_u` 用实际 base R；要求 `β>0` 且修正方向 `Δp_C2·d_P_init<0`），`P ← P + β u u^T`；
3. 用 base R 执行 Joseph 更新；本帧跳过 `bounded_xy_inflation`；必要时 `bypass_monitor_scaling=true`；若 fitness Suspect，`force_usable=true`；
4. 更新后检查 `||Δp_C2||≤1.05 c_max` **且** `Δp_C2·d_P_init<0`；任一不满足则回滚并减半 β 重试（最多 3 次）；仍失败则本帧不修正（符号错误不得通过减半掩盖，记 `SIM8_SIGN_ERROR`）；
5. 若更新被拒绝（NIS/域检查），**整体回滚** `Estimate + held + lidar_state + sim8_state`（B-3/N-12），reason `SIM8_CORRECTION_REJECTED`；
6. 接受则更新 `d_P_rem += Δp_C2`、`corr_total += ||Δp_C2||`，记录 `action=INFLATE_STEP`、`beta`、`d_P_init`、`d_P_rem`、`c_actual`、`c_max`、`corr_total`；继续 Recovering，逐帧重复；
7. 停止条件（任一）：`||r_xy||≤c_max`、`||d_P_rem||≤c_max`、`corr_total≥corr_max_m=2.0 m`、恢复时长 ≥1.0 s。达到 `corr_total` 上限或时长上限仍不收敛 → AMBIGUOUS；达到残差条件 → Confirming。

### 8.3 为什么不是覆盖/放大 R/一次性大膨胀

- 覆盖状态 = 直接相信单路绝对观测，违反 P1；
- 放大 R = 降低观测权重，方向相反；
- v1 一次性 β=||d_V||² 会产生 1.35–1.88 m 阶跃；v4 改为逐帧 ≤c_max（10 Hz 0.30 m，19.3 Hz 0.155 m），由 Joseph 自然修正，总时长 ≤1.0 s；
- `d_P` 必须由独立速度参考解释（幅度/方向/横向三重门），稳定偏移无法通过 P5。

### 8.4 明确拒绝

| 情形 | 结果 | 原因 |
|---|---|---|
| 常量绝对偏移（无 d_P 或幅度不符） | 基线/AMBIGUOUS | P1/P5；SIM-7 +1 m 反例 |
| 纯 IMU 零偏、无速度交叉证据 | AMBIGUOUS | P3/P4 |
| `||d_P||>2.0` 或 `||r||>2.0` | AMBIGUOUS | 超出有界恢复 |
| 故障源≠融合源 | 只监视 | 无漂移 |
| y-only 故障/横向漂移 >0.30 m | AMBIGUOUS | P6 |
| 单源 | 不恢复 | 无交叉证据 |
| yaw 创新 >1° | AMBIGUOUS | 几何不可靠 |

### 8.5 与 monitor / bounded inflation 的关系

- monitor 语义保留；C2 只在恢复帧旁路 ×25，且该帧仍写入 monitor 状态。
- C2 不改 monitor 阈值/isolate/50 帧上限。
- C2 与 `bounded_xy_inflation` 不叠加：恢复帧用 base R；若基线本会触发 bounded inflation，记录但不重复膨胀。

---

## 9. 架构与 DelayedReplay 集成（修复 B-3）

### 9.1 组件

`Sim8CredibilitySupervisor`（`include/eskf_localizer/sim8_credibility_supervisor.hpp`，Eigen-only，可平凡拷贝）：

- Config：enable、diagnostics_only、阈值、窗口、抑制时长、c_max 系数、soft_nis、fallback 等；`validate()` 检查 `window_s>0`、`0<cos<1`、`0≤β_max`、`c_max>0`、`suppress_s>0` 等。
- State（进入 `Snapshot`，固定数组，无堆分配）：phase、epoch、**ESKF 位姿环（32 项：stamp、处理后 `p`、yaw，供 `t_ref` 回溯）**、`d_P_window/d_P_init/d_P_rem`、上一 NDT pose/stamp（仅 accepted 帧）、速度窗口环形缓冲（**每源 256 项**，Kistler/Wheel 各一，按 source+stamp 去重；Loop8 实车 250 Hz 下 64 项只覆盖约 0.26 s，0.5 s 端点窗口缺半程，故按 ≥500 Hz 余量取 256）、`trust_source`、`rho_l/rho_p`、`motion_ok`、`corr_total`、residual-watch 状态、`veto_source`、`suppress_wheel`（`fallback=false` 时对 Wheel 的额外 veto）、`suppress_until_ns`、`confirm_since_ns`、`last_action`、`reject_reason` 等。位姿环在每个 LiDAR 事件处理完后追加（accepted/`SIM8_FORCED` 写更新后位置；hold 写传播后位置），因此被 hold 的窗口仍能提供 `t_ref`；环内旧值只在回滚/迟到重放时刷新。
- 纯函数：`motionResidual`、`classifySource`、`attribution`、`betaForCap`；状态更新：`onLidarPreview`、`onLidarApplied`、`onOptical`、`onWheel`、`onImu`（仅记录 yaw/速度窗口边界）。

### 9.2 插入点（与实际代码一致）

`DelayedReplay::step` 的非 Legacy LiDAR 分支：

```cpp
const auto decision = lidar_manager_.evaluate(s.estimate.x, *p);  // const，无副作用；sim7 注入仍在 update 内
auto full = lidar_.linearize(s.estimate.x, *p);                   // 与 update 内同一模型
full.R = decision.base_R;
const Eigen::MatrixXd S = full.H*s.estimate.P*full.H.transpose() + full.R;
const double base_nis = full.residual.dot(S.ldlt().solve(full.residual));
// C1c 先判断；hold 时只写诊断，不提交 onLidarPreview 的 accepted 状态
if (!sim8_.residualHold(s.estimate, *p, decision, base_nis, s.lidar_state, s.sim8_state)) {
  sim8_.onLidarPreview(s.estimate, *p, decision, base_nis, s.lidar_state, s.sim8_state);
  auto r = lidar_manager_.update(s.estimate, *p, lidar_, s.lidar_state,
                                 sim8_.bypassMonitorScaling(),
                                 sim8_.forceUsable(),
                                 &decision);   // 复用预览，避免第二次 evaluate
  sim8_.onLidarApplied(r, s.estimate, s.sim8_state);
} else {
  sim8_.onLidarHeld(*p, s.sim8_state);         // 写传播后位姿入环；不写 accepted 位姿、不更新 d_P_window
}
```

- `evaluate()` 已是 public const，返回 `Decision{quality, usable, base_R, R, inflation, projection}`；`update()` 增加可选的 `const Decision* preview`，传入时直接复用，避免 §11 所说“evaluate 成本不变”与实际两次调用矛盾；未传入的既有调用仍内部 `evaluate`。
- `base_nis` 用 `lidar_.linearize` + `decision.base_R` 计算（与 `update()` 内 monitor 前 `base_nis` 同一公式）；**不使用** `raw_model_nis`（monitor ×25 后）或 `raw_nis`（fixed reference）。
- `forceUsable()` 只在 `decision.reason=="BACKEND_FITNESS_SUSPECT"` 且 §7.4 全部条件满足时为 true；`update()` 内只把该一种 Suspect 置为 usable/Good，并保留 `_SIM8_FORCED` reason，不改变其他 quality 路径。
- `update()` 增加默认 false 参数：`bypass_monitor_scaling`、`force_usable`，以及默认 nullptr 的 `preview`；默认调用（Legacy/生产）不变。
- **关闭态**：`sim8.enable=false` 时不调用 `evaluate`/`onLidar*`，直接走原 `update`；`bypass=false`、`force=false`、`preview=nullptr`。

### 9.2.1 激活条件（修复评审 B-6）

`DelayedReplay::step` 的 LiDAR 路径由 `lidar_manager_.config().mode` 决定：`LegacyFixed` 分支直接在 `delayed_replay.cpp` 内做质量注入、物理门和 Joseph 更新，**不调用** `evaluate()/update()`，也不经过 monitor。节点默认参数是 `lidar.mode="legacy_fixed"`（`eskf_node.cpp`），而 SIM-1 基线使用 `research/sim1/eskf_sim.yaml` 的 `calibrated_fixed`。

因此：

- **C0/C1/C2 只在 `calibrated_fixed` 或 `quality_adaptive` 下注册**；若 `sim8.enable=true` 且模式为 `LegacyFixed`，**优先抛错**（`SIM8_REQUIRES_MANAGED_LIDAR_MODE`），不做静默 inert；抛错点在 `src/eskf_node.cpp` 的参数解析/校验处，因为 manager 的 `Config::validate()` 不知道 `sim8.*` 配置。
- **Legacy 路径**：SIM-8 不修改其行为；C1/C2 不适用；为保持配置语义单一，本设计的 V1 也不在 Legacy 下声明支持（shadow 事件只在 `sim8.enable=true` 时派发，而该组合被拒绝）。**E0 的“逐位不变”在 Legacy 和 `calibrated_fixed` 关闭态各跑一遍；E1 只在 `calibrated_fixed` 诊断态（`enable=true, diagnostics_only=true`）跑**，Legacy 不提供诊断模式，避免“Legacy + enable=true 抛错”与“E1 需要 enable=true”自相矛盾。若未来要验证 Legacy+V1，另立配置与实验，不属于本设计。
- **实验配置**：E2–E5 使用 SIM-1 的 `calibrated_fixed` 配置并显式记录；B0/B1 对照臂必须与候选臂同模式。若将来要在 Legacy 下验证，只作为独立范围，不在本设计内。
- 该条件写入 `SIM8_RESULTS.md` 的每次运行 manifest，避免“默认启动未生效”被误读为算法失败。

### 9.3 Snapshot、回滚与确定性

- `DelayedReplay::Snapshot` 增加 `Sim8CredibilitySupervisor::State sim8_state`；实测 `State`=15,208 B，`Snapshot`≈17.3 KB（速度窗口每源 256 项×24 B×2≈12 KB + ESKF 位姿环 32×40 B≈1.3 KB + raw NDT 环/历史/其余≈2 KB；`LidarObservationManager::State` 原有）。原 <10 KB 目标按 100 Hz/64 项设定，250 Hz 实车覆盖不足后放宽到 <20 KB。
- 每次试探更新前保存完整 `Snapshot`（estimate+held+lidar_state+sim8_state）；拒绝时整体还原（N-12）。
- 所有时间用 Header 时间；`suppress_until_ns`、`confirm_since_ns`、`epoch` 都在 State 内。
- 迟到事件：回滚后按时间序重放，`sim8_state` 一起回滚（含 ESKF 位姿环与 `suppress_wheel`）；跨 epoch 的迟到事件重新分类。`sim8.enable=true` 时，Wheel/optical 的 shadow 事件已进入 replay（去重键含 `supervisor_only`，§6.3），因此上游 `VelocityInputManager` 的抑制不再导致监督器缺样本；fallback 的真实 Wheel 融合事件仍由 veto 状态决定，迟到重放按事件重算。shadow 事件本身不写位姿环（它不在 LiDAR 分支），重放不改变 `d_P_window`。

### 9.4 数据流

```text
LiDAR event → evaluate → C1c residual watch (hold? only diagnostics)
            → supervisor preview (motion/attribution)
            → [C1 flags / C2 P inflation + veto]
            → manager update (base/×25 bypass, force_usable, preview reuse)
            → supervisor applied (state/epoch)
Optical/Wheel → normal selection event (fusion)
             → shadow event (supervisor_only, always under sim8.enable)
             → DelayedReplay step: supervisor window update; shadow no-op
             → fusion event: veto check → skip or update
             → StateEstimator fallback (optional)
```

---

## 10. 代码修改范围

| 文件 | 修改 | 默认 |
|---|---|---|
| `include/eskf_localizer/sim8_credibility_supervisor.hpp` / `src/sim8_credibility_supervisor.cpp` | 新类、Config/State/Decision、validate、纯函数 | 新增 |
| `include/eskf_localizer/delayed_replay.hpp` | Snapshot 加 `sim8_state`；访问器 `sim8Veto()`、`sim8State()`；shadow 事件 no-op 路径 | 固定 |
| `src/delayed_replay.cpp` | `evaluate` 预览、C1c hold、supervisor 调用、C2 膨胀、抑制分支（`fallback=false` 时 Wheel 也 skip）、shadow no-op、ingest 去重键含 `supervisor_only`、完整回滚 | 关闭 inert |
| `include/eskf_localizer/manager/lidar_observation_manager.hpp` / `.cpp` | `update` 增加 `bypass_monitor_scaling`、`force_usable`、可选 `preview`；`out.base_nis`（monitor 前、用 base_R）；仅 fitness 质量可 force。`sim7_quality_reject` 仍留在 `update`（依赖 `State::first_lidar_stamp_ns`，`evaluate` 为 const、无 State 入参；N4-2），且 `sim8.enable=true` 时禁止与 `sim7_quality_reject` 同开（互斥校验） | 默认 false/null |
| `include/eskf_localizer/adapters/lidar_pose_adapter.hpp` / `.cpp` | `SentinelPolicy`；标记 `covariance_sentinel` | Reject |
| `include/eskf_localizer/measurements/optical_velocity.hpp` / `wheel_velocity.hpp` | `supervisor_only=false` 字段（shadow 事件） | false |
| `include/eskf_localizer/manager/velocity_input_manager.hpp` / `.cpp` | `setOpticalVeto`；fallback 时提交 Wheel；零速/卡死可用同一窗口 | fallback=false |
| `include/eskf_localizer/state_estimator.hpp` / `.cpp` | 读取 `replay_.sim8OpticalVeto()`；传给 velocity manager；`sim8.enable` 时派发 shadow 事件 | 关闭 inert |
| `src/eskf_node.cpp` | 参数解析/校验/诊断发布；`sim8.enable=true` + Legacy 抛错；E0 两种模式，E1 仅 calibrated_fixed | enable=false |
| `test/test_sim8_supervisor.cpp` | 新 gtest：关闭态、运动/归因、限幅、回滚、抑制、fallback | 新增 |
| `test/test_lidar_manager.cpp` | monitor 旁路/force_usable 回归 | 新增用例 |

**不改**：`eskf_state.cpp` 的 inject/重置、`eskf_filter.cpp` 的 Joseph/NIS/姿态上限、NDT-OMP 前端、地图、Seed 生成。

### 10.1 参数（默认关闭）

```text
sim8.enable=false
sim8.diagnostics_only=false
sim8.covariance_repair=false
sim8.sentinel_policy="reject"
sim8.sentinel_substitute=false
sim8.soft_nis=6.0
sim8.residual_gate=true
sim8.residual_gate_m=0.50
sim8.residual_gate_ratio=0.50
sim8.residual_gate_tol_m=0.50
sim8.residual_gate_jump_m=0.50
sim8.residual_gate_hold_max_s=2.0
sim8.motion.enable=false
sim8.motion.k_sigma=4.0
sim8.motion.wheel_sigma_scale=1.5
sim8.motion.sigma_floor_m=0.0
sim8.motion.max_dt_s=0.35
sim8.motion.window_s=0.5
sim8.motion.window_tol_m=0.40
sim8.motion.persistence_n=2
sim8.motion.persistence_m=3
sim8.velocity.window_s=0.5
sim8.velocity.disagree_mps=0.60
sim8.velocity.severe_disagree_mps=2.5
sim8.velocity.zero_eps_mps=0.05
sim8.velocity.zero_other_mps=0.5
sim8.velocity.zero_dwell_s=0.5
sim8.velocity.fallback=false
sim8.recovery.enable=false
sim8.recovery.min_dp_m=0.40
sim8.recovery.max_dp_m=2.0
sim8.recovery.attribution_cos=0.80
sim8.recovery.orth_tol_m=0.50
sim8.recovery.magnitude_tol_m=0.50
sim8.recovery.lateral_tol_m=0.30
sim8.recovery.longitudinal_ratio=0.80
sim8.recovery.cap_rate_mps=3.0
sim8.recovery.cap_max_m=0.30
sim8.recovery.beta_max_m2=4.0
sim8.recovery.corr_max_m=2.0
sim8.recovery.max_recovery_s=1.0
sim8.recovery.suppress_s=0.5
sim8.recovery.suppress_max_s=2.0
sim8.recovery.confirm_frames=2
sim8.recovery.yaw_enable=false
```

所有参数在 `Config::validate()` 中检查；非法值抛异常，不静默回退。

---

## 11. 计算开销

- 每个 NDT 帧：`evaluate` 一次并由 `update(preview)` 复用；监督器 O(1) 速度窗口更新 + 2×2 运动残差 + 一次 15×15 rank-1 膨胀（仅在 C2 帧）；无新矩阵求逆（Joseph 已有）。
- 每个速度样本：环形缓冲 O(1)；`sim8.enable=true` 时每个 optical/wheel 样本多一个 shadow 事件，500 ms 历史约增加 125 个轻量事件/源（250 Hz）；关闭态零额外事件。
- `Snapshot` 增加 ~17 KB；500 ms horizon 下 250 Hz 速度+100 Hz IMU+20 Hz LiDAR 约 190 个快照，复制 ≈3.2 MB/滤波器；100 Hz 仿真约 80 个快照 ≈1.4 MB；需在基准中验证 P99。
- 预算：监督器 P99 ≤10 µs/帧；完整融合 P99 相对基线增量 ≤5%；实车 19.3 Hz 留足余量。

---

## 12. 实验设计

### 12.1 数据与脚本

- 正常：SIM-1 `output_0.mcap` + SIM-0 IMU/Kistler/Wheel，[20,200] s。
- 固定回放：SIM-6B/SIM-7 工具；`research/sim8/inject_sim8.py`（哨兵、速度故障 0.5/1/2/5 s、常量偏移、错误跳变、高 fitness+漂移、monitor 锁存序列、两源同向偏差）、`run_sim8.py`、`analyze_sim8.py`。
- 实车：`/media/ltc/T7/loop7_loc`、`loop8_loc` 只读；不做前端/地图修改。
- 新脚本只写外置卷 `SIM-8/`；仓库只保留源码/配置/结论。

### 12.2 注入只用离线 GT

速度故障的 body 旋转可用离线 GT 姿态（与 SIM-6B 一致）；在线节点只看到改写后的传感器消息，不看到 GT/标签/窗口。实车片段无 GT 时，用多源运动一致性、状态连续性、速度和 NDT 利用率评分，不把生产 EKF/NDT/Kistler 当真值。

### 12.3 实验矩阵

| ID | 场景 | 目的 | 通过判据 |
|---|---|---|---|
| E0 | 正常，enable=false；Legacy 与 calibrated_fixed 各一 | 逐位不变 | canonical trace sha256 相同；Estimate 0 容差 |
| E1 | 正常，`calibrated_fixed`，diagnostics_only=true（不再要求 Legacy 臂） | 诊断零动作 | 0 次 action；指标差 ≤0.002 m/0.002°；记录 would-be V1 抑制率（10/19.3 Hz 分列），按 §13.1 正常观测误伤率 ≤0.1% |
| E2a | 哨兵协方差 + 正确 NDT | C1 哨兵 | ≥99% 正确帧接纳；P95 不劣于基线+0.05 m |
| E2b | 注入 fitness=12 m²（≥suspect_min=10）且位姿不变（`fitness_backend=ndt_omp`，manifest 记录） | C1 fitness 旁路 | ≥99% 接纳；trace 出现 `BACKEND_FITNESS_SUSPECT`→`_SIM8_FORCED`；不因 fitness 拒绝 |
| E2c | monitor 锁存 + 原 NIS 正常 | C1 提前释放 | 本帧 base R；不引入振荡；0 大创新接纳 |
| E3a | Kistler +1 m/s，0.5/1/2 s | V1/C2 | 0.5 s 若未进 Recovering 记“基线安全”；1/2 s 恢复 ≤0.8 s；峰值 ≤1.0 m；故障后 5 s RMSE ≤基线+0.10 m |
| E3b | Kistler +2 m/s，0.5 s；+2.5 m/s，0.67 s 为边界 | C2 上界 | 0.5 s：`||d_P_window||≈1.0`、`||r||≈1.0`、单帧 ≤c_max、峰值 ≤1.8 m、恢复后 ≤基线+0.20 m；边界子例 `||d_P_window||≈1.25`、`||r||≈1.68`，若检测时 `||r||>2.0` 则 AMBIGUOUS，单独报告，不计入通过率 |
| E3c | +3 m/s 1/2 s；20 s 质量拒绝 | 极端边界 | +3 m/s：`SEVERE_DISAGREEMENT`，0 次 C2（V1 可抑制），报告峰值与 AMBIGUOUS；20 s 质量拒绝：0 次 C2、0 次大重置，报告基线漂移（不设 ≤5 m 通过线，SIM-7 A20 实测 6.45 m） |
| E3d | 注入 fitness=12 m² + Kistler +1 m/s 1 s（`fitness_backend=ndt_omp`） | 组合目标 | C2 仍触发；fitness 不阻断；manifest/trace 记录 backend 与注入值 |
| E4a | 稳定 +1 m Y 偏移（阶跃注入） | 反例 | 跳变触发 B + residual watch hold；0 次 C2；不得被“恢复”掩盖 |
| E4b | 错误 NDT 跳变 1/2/5 m | 反例 | 1/2 m：跳变触发 B hold，0 接纳；5 m：物理门拒绝；0 次 C2 |
| E4c | 稳定偏移 + 0.5 m 漂移 | P5 反例 | 幅度不一致 → hold/AMBIGUOUS |
| E4d | 两源同向 1 m/s 偏差 + 正确 NDT 0.6 m | 共同模式反例 | 0 次 C1c hold；不得用 AGREE 的 d_P 拒绝正确 NDT |
| E5 | 闭环 +1 m/s 1 s / 哨兵，含无注入正常对照臂（N_base/N_sim8b） | 闭环安全 | XY RMSE ≤1.5×基线；无 >5 m 外溢；Seed 跳变 ≤0.5 m |
| E6a | 合成光学零速（0.8 m/s，2 s） | OPTICAL_STUCK | 0.5 s 内识别；抑制后漂移 ≤0.5 m；否则 AMBIGUOUS |
| E6b | 合成 Wheel 零速（2 s） | WHEEL_STUCK | 对称；0.5 s 内识别；漂移 ≤0.5 m |
| E6c | 真实 Loop7 输入审计 | 事实确认 | 只报告 Kistler/Wheel/twist 的实际值；不声称复现 |
| E6d | Loop8 NDT-only 片段 | 实车适配 | 无 GT；报告 NDT/速度一致性、拒绝/接纳、状态连续性；不声称绝对精度 |
| E6e | 19.3 Hz 合成 Kistler +1 m/s（SIM-1 重采样或 Loop8 注入，`sigma_floor_m=0.10`） | 19.3 Hz 源归因 | 0.5 s 窗口纵向残差 Kistler≈0.5 m、Wheel≈0.1 m；`match(Wheel)`；ρ_P=SUSPECT；至少一次 V1/C2；正常 19.3 Hz 段窗口误归因率不高于 10 Hz 臂 |
| E7 | 正常全程/未参与调参的异常窗 | 泛化 | 0 误动作（含 V1 误抑制）；指标不劣化 |

**统一实验配置**（除被测开关外固定，写入 manifest）：`lidar.mode=calibrated_fixed`、`sim8.enable=true`、`sim8.motion.enable=true`、`sim8.velocity.fallback` 按臂、`sim8.residual_gate=true`、`sim8.recovery.enable` 按臂（B4 off / B5 on）、`monitor.enable` 按 E2c 需要、`fitness_backend` 按 E2b/E3d 设为 `ndt_omp`（其余留空）、`sim7_quality_reject` 仅质量拒绝实验开启。E0 在 Legacy 与 calibrated_fixed 关闭态各跑一遍；E1 只在 calibrated_fixed 诊断态跑。

**对照臂**（同输入/地图/初始化/前端/评分网格）：

- B0 原基线；
- B1 `kistler.reliability_first_low_speed=true`；
- B2 C1 观测侧；
- B3 V1 速度抑制（fallback off/on 分开）；
- B4 C1+V1；
- B5 C1+V1+C2。

只有 B4/B5 相对 B0 有稳定收益且不增加错误接纳，才保留联合方案。E5 只在 E0–E4 全过后执行。

### 12.4 断言与 canonical 序列化

每次运行记录：`sim8_phase`、`rho_l`、`rho_p`、`motion_x/y/yaw`、`motion_win_long_k/w`、`trust_source`、`vel_mu_x`、`d_p_x/y`（含 `d_p_window_x/y`、`d_p_init_x/y` 与 `d_p_rem_x/y`）、`r_x/y/yaw`、`base_nis`、`raw_model_nis`、`beta`、`beta_sign_ok`、`c_actual`、`c_max`、`corr_total`、`veto_source`、`suppress_wheel`、`would_be_veto`（diagnostics_only 下本应抑制的源）、`suppress_until`、`sentinel_substituted`、`fitness_bypassed`、`shadow`（该事件是否仅影子输入）、`action`、`reason`、`epoch`。

- 正常：`action` 全 NONE，`veto_source` 全 NONE，`corr_total=0`，`shadow` 不影响融合（影子事件 reason 为 `SIM8_SHADOW_ONLY`，Estimate 不变）。
- E3c：+3 m/s 因 `|μ_x|=3.0 > severe_disagree_mps=2.5` 必为 `SEVERE_DISAGREEMENT`，0 次 C2、0 次大重置；20 s 质量拒绝 0 次 C2、0 次大重置，只报告基线漂移。
- E4：0 次 C2；E4d 0 次 C1c hold。
- E3a/E3b 只对 C2 开启臂（B5）断言 Recovering/Confirming；B3 单独报告 V1 veto 计数。每个 E3 子例记录 C2 action 计数与 V1 veto 计数；未进入 C2 的记为“基线安全/V1-only”，不计入 C2 恢复统计。
- 符号断言（B3-1）：E3a 每次进入 C2 的帧必须 `beta>0` 且 `Δp_C2·d_P_init<0`；若 `beta<=0` 或方向相反，该次 C2 记失败，不允许以“参数恰好为 0”解释。
- 19.3 Hz 断言（B3-2）：E6e 中 `|motion_win_long_k|≈0.5`、`|motion_win_long_w|≈0.1`，`match(Wheel)` 唯一；不得因 `sigma_floor_m=0.10` 把两源都判为匹配。
- 回溯窗口断言（B4-1）：E3a 每个进入 Recovering 的子例记录入口帧的 `d_p_window`、`r_xy`、`|‖r_xy‖−‖d_P_init‖|`；断言幅度差 ≤0.50 m（P5 同门）且两者反向；2 s 子例必须至少一次进入 Recovering，未进入即计失败，不得以“基线安全”回避。
- 回退断言（B4-2）：`OPTICAL_FAULT ∧ fallback=false` 的 0.5 s 抑制窗内，Wheel 的 `fused=true` 事件数必须为 0（shadow 事件不计、reason 为 `SIM8_SHADOW_ONLY`）；`fallback=true` 下断言 veto 后 Wheel 按事件被融合（`fused=true`≥1）；两臂分别报告。
- E0 语义（N4-4）：0 容差比较以 `update()` 内部那次 `linearize`/Joseph 的结果为准；预览侧 `linearize` 只供监督器判断，不参与 Estimate。
- trace schema：固定字段顺序、`%.17g` 或整型、禁用 wall-clock/指针/未初始化 padding；sha256 对 canonical 文本计算。

### 12.5 可比性

固定回放与基线同一 GT 网格、同一前缀；闭环用 SIM-5B 公共脚本；100 s 前缀不与全程 SIM-1 混报。GT 只离线评分。

### 12.6 唯一允许的小网格

只对归因余弦 `κ∈{0.70,0.80,0.90}` 做 3 点边界敏感性，仅 E3a/E4；其余常量不扫。正常性能不参与选参。

---

## 13. 验收指标与固定阈值

### 13.1 指标（必须分别报告，不以单一 XY RMSE 代替）

| 类别 | 指标 | 基线锚点 | 通过阈值 |
|---|---|---|---|
| 正常 | XY RMSE | 0.343192 m（100 s） | ≤ +0.002 m |
| 正常 | 纵向/横向 RMSE、P95/P99 | 同基线 | 各项 ≤ +0.002 m |
| 正常 | Yaw RMSE/P95/P99 | 0.331491° P95（100 s） | ≤ +0.002° |
| 正常 | 正常观测误伤率（含 V1 误抑制） | 0 | ≤0.1%；10/19.3 Hz 分列 |
| 预融合保护 | 错误接纳率（错误源被融合帧） | 基线 | 相对基线下降 ≥50% |
| 预融合保护 | 正确观测误拒率 | 基线 | 不高于基线 |
| 预融合保护 | 正确 NDT 被 residual hold 率（正常段） | — | ≤0.1%；hold 期内不丢弃，只延迟决策 |
| 预融合保护 | 识别时延（故障→veto/abstain） | — | 1/2 s 故障 ≤0.8 s；0.5 s 故障允许基线安全 |
| 预融合保护 | 实际速度决策 | — | 输出每帧 source/veto，审计 100% |
| 正确观测利用 | 高 fitness 正确 NDT 接纳率 | — | ≥99% |
| 正确观测利用 | 实际 R/K、有效修正 | — | 记录并报告；不得用异常结果调参 |
| 状态修正 | 最大误差/恢复时间 | — | 峰值 ≤1.0 m（+1 m/s 1/2 s）；从异常结束计恢复 ≤0.8 s |
| 状态修正 | 单次事件累计修正 | — | `corr_total≤2.0 m`；达上限即 AMBIGUOUS，不继续放大 |
| 状态修正 | 恢复后 5 s 残差 | 基线 | ≤ +0.10 m |
| 状态修正 | 速度/Yaw/零偏一致性、二次漂移 | — | 无 >0.2 m/s、>0.5°、>0.3 m/s² 的持续偏差 |
| 错误恢复保护 | 稳定偏移错误接纳 | 基线 98/100（SIM-7） | 不高于基线；C2 0 次 |
| 错误恢复保护 | 错误跳变错误接纳 | — | 0 次 |
| 错误恢复保护 | 状态污染 | — | 无 >1 m 的不可恢复污染 |
| 工程 | 新模块耗时 | monitor 0.39 µs | P99 ≤10 µs/帧 |
| 工程 | 融合 P99 | — | 增量 ≤5% |
| 工程 | 输出连续性 | — | 修正量 `‖p_post−p_prior‖≤1.05·c_max`（每帧）；相邻输出加速度（二阶差分）不超基线最大值的 1.5 倍；不约束原始相邻位置差（正常 30 m/s 下即 ~3 m/帧） |
| 工程 | Seed 反馈 | — | 记录修正后 Seed 与 NDT 输出的最大单帧变化；闭合环不出现 >0.5 m 的 Seed 阶跃（实测，不作保证） |
| 工程 | DelayedReplay 一致性 | — | 含 sim8_state 的回滚/迟到事件 0 差异 |
| 实车 | 10 Hz 与 19.3 Hz | — | 分别报告；不以仿真代替实车 |

### 13.2 固定常量

| 常量 | 值 | 依据 |
|---|---|---|
| NIS 门 | 22.457744 | 现有 χ²6,0.999 |
| soft NIS | 6.0 | 独立释放门；正常 0 触发待 E1 |
| 物理门 | 5 m/5° | 现有 |
| 固定 R | 0.25 m²/(1°)² | 仿真 calibrated_fixed；实车用消息协方差（A3） |
| 修正上限 | 0.15 rad/0.03 rad/s/0.3 m/s² | 现有 |
| 哨兵 | 100 m²/50 rad² | 现有 |
| Kistler R | 0.26 m²/s² | SIM-5B |
| 速度/位移回看窗口 | 0.5 s | 设计；`d_P_window` 锚点为最近 `stamp≤t_k−0.5 s` 的 NDT 帧，含检测延迟内漂移（B4-1） |
| 低速规则 | 1.0 m/s | 现有 |
| Kistler 残差门 | 5.0 m/s | 现有 |
| 回滚 horizon | 500 ms | 现有 |
| k_motion | 4.0 | 短区间 P99/σ≈3.6；去均值 |
| dt 上限 | 0.35 s | 正常 max 0.30 s |
| 持续性 | 运动 2/3；速度窗 3/4 | SIM-7；速度窗误报控制 |
| 运动窗口 | 0.5 s，判定 0.40 m；源归因需对方超差 | 19.3 Hz 端点噪声≈0.11 m；+1 m/s→0.5 m；两源在容差内时顺序不构成故障证据 |
| σ 下限 | 0（10 Hz）/0.10 m（19.3 Hz） | A6 实测帧间噪声 |
| 速度分歧 | 0.60 m/s（0.5 s 均值，3/4 帧） | 实测窗口均值 std 0.239（SIM-1）/0.145（Loop8）；0.60≈2.5σ/4.1σ；正常越限率约 1% 需 E1 实测 |
| 严重分歧 | 2.5 m/s | 低于 +3 m/s 边界；高于正常 0.60 的 4 倍 |
| zero eps/other/dwell | 0.05/0.5/0.5 s | 正常 0.00% |
| 抑制 | 0.5 s 可再生，最多 2.0 s | 覆盖 2 s 主案例 |
| 归因 cos | ≥0.80 | 约 37° |
| 正交/幅度/横向容差 | 0.50/0.50/0.30 m | 2×NDT σ/量纲一致/纵向限制 |
| min/max d_P | 0.40/2.0 m | 0.40 为 19.3 Hz 0.5 s 窗口噪声 3.6σ 下限（10 Hz 同值保守）；2.0 为主案例上界 |
| c_max | min(0.30 m, 3.0 m/s·dt) | 输出连续性 |
| β_max | 4.0 m² | 上限 |
| max_recovery | 1.0 s | 逐帧分摊 |
| confirm | 2 帧 | 与 monitor release 一致 |
| yaw | 1.0° | 现有物理门量级 |
| 监督器 P99 | 10 µs | 预算 |

---

## 14. 风险与失效边界

### 14.1 风险表

| 风险 | 机制 | 缓解 | 残余 |
|---|---|---|---|
| 共享输入错误归因 | Kistler 故障时参考也坏 | 双参考 + NDT 选源；单源不恢复 | 高滑移/Wheel 也坏 → AMBIGUOUS |
| 常量偏移被误修 | 相对运动一致 | P5 幅度门；无 d_P 不动作 | 基线仍可能接纳偏移 |
| 哨兵替换过度信任 | 用固定 0.25 m²/(1°)² 替换真实大协方差 | 实车禁用替换、直接使用消息 R；仅 `sim8.sentinel_substitute=true` 的仿真哨兵实验启用 | A3 已核实：位置低估约 5×、yaw 约 2×10³× |
| monitor 旁路振荡 | 单帧 base R | 仅 base-NIS≤6.0；状态照常推进 | 需回归 |
| 抑制期无速度 | 上游未提交 Wheel | `fallback=false` 时 Kistler+Wheel 同时 veto，保证纯 IMU；`fallback=true` 才回退 Wheel | 2 s 纯预测误差 |
| Wheel 滑移 | 轮速不可信 | 只在光学故障时作参考；单源不恢复 | 极限工况 |
| 输出跳变 | 逐帧修正 | c_max + 更新后检查/回滚 | 0.30 m 阶跃 |
| 默认模式不生效 | 节点默认 `legacy_fixed`，不走 evaluate/update | 显式要求 `calibrated_fixed`；Config 校验；manifest 记录 | Legacy 下 C1/C2 不适用 |
| 回滚不一致 | 状态未快照 | Snapshot 含 sim8_state；整体还原 | 上游丢弃事件边界 |
| Seed 闭环放大 | 修正改变输出 | E5 前不闭环；Seed 跳变门 | 未见大漂移才启用 |
| 5 s/20 s | 超界 | AMBIGUOUS | 外部重定位 |

### 14.2 失效边界

1. 绝对地图分支错误：不解决；AMBIGUOUS + 外部重定位/多 Seed（范围外）。
2. 漂移 >2 m：不恢复。
3. 无速度交叉证据（单源、纯 IMU 零偏）：不恢复。
4. Loop8 无 LidarMatch 元数据：fitness/score/correspondences 不可用；只依赖协方差+运动+持续性。
5. 高滑移且 Wheel 不可信：AMBIGUOUS。
6. 横向（y）故障：不支持；y-only AMBIGUOUS。

### 14.3 与生产的关系

默认关闭；生产配置不启用；实车验证另立实验；生产仓库只读。

### 14.4 未验证假设

| ID | 假设 | 影响 | 验证/状态 |
|---|---|---|---|
| A1 | Loop8 只有 NDT 位姿、无注册质量元数据 | 实车证据受限 | 话题/消息核对：已确认无 LidarMatch |
| A2 | 0.5 s 窗口均值噪声与 N_eff；Wheel 参考噪声 | 已实测：std 0.239/0.145，N_eff 1.05/8.6；门改为 0.60 | `sim8_design_validation.md`；实车行驶段复核 |
| A3 | Loop8 哨兵=未填充 | 已否证：协方差为真实值（x P50 1.20 m²、P99 3.19；yaw P50 0.60 rad²），哨兵 0% | 不做 0.25 m² 替换；实车用实际 R |
| A4 | fitness 仅诊断，无新门 | 绝对门 4/10 在正常数据 0 触发；相对 z 会出现（z>9 共 31 帧），但不用于判定 | 保持诊断/旁路，不加相对 z 门 |
| A5 | Loop7 生产 `twist_from_ins` 恒 0 事件根因未确认 | 已确认 Kistler 输入非零（vx mean 1.06、min 0.22），只有 `twist_from_ins`/`wheel_velocity` 输出为 0；ESKF 不消费该输出 | E6 只是合成类比；根因不在本轮范围 |
| A6 | 19.3 Hz 短区间 σ 是否 dt 线性 | 实测近似与 dt 无关（0.05→0.10 s 仅 1.11 倍）；按 dt 缩小会低估 | 实车用 `sigma_floor_m=0.10`；10 Hz 用实测表 |
| A7 | 观测符号与 inject 一致 | 数学 | 代码走查/雅可比测试 |
| A8 | Wheel vx 与 Kistler body x 同轴、杠杆补偿 | 残差偏置 | 适配层核对 |
| A9 | 设计窗口代表正常行为 | 阈值泛化 | 全程分段 |
| A10 | 关闭态不影响 manager State | 逐位不变 | gtest 0 容差 |

---

## 15. 实现顺序与候选阶梯

### 15.1 阶梯

| 阶梯 | 内容 | 默认 | 进入条件 |
|---|---|---|---|
| C0 | 监督器骨架、State/Snapshot、诊断、关闭态 | 关闭 | E0/E1 通过 |
| C1 | 哨兵、monitor 提前释放、fitness 诊断化/旁路 | 关闭 | E2a/b/c 通过；E4 0 触发 |
| V1 | 零速/卡死/窗口分歧、抑制、可选 Wheel 回退 | 关闭 | E6a/b、E3a 保护通过 |
| C2 | 三路运动归因 + 逐帧限幅修正 | 关闭 | E3a/b/d、E4c、E5 通过 |
| C3 | yaw、永久源切换、5 s | 关闭研究 | 新证据+独立评审 |

### 15.2 实现顺序

1. C0 骨架 + Snapshot + 关闭态 gtest。
2. C1 哨兵（仿真）→ E2a；实车 audit 后决定启用。
3. C1 monitor 旁路 + fitness 旁路 → E2b/c；回归。
4. V1 零速/卡死 + 窗口 + 抑制；fallback off/on 两臂 → E6a/b、E3a 基线对照。
5. C2 三路运动/归因/β/限幅/回滚 → E3/E4。
6. E5 闭环（独立 DDS domain、库来源断言）。
7. E6c/d 实车审计/片段；E7 泛化。
8. 结果、归档、提交；未通过候选默认关闭并记录原因。

### 15.3 复审清单

- B-0：干预带可达；0.1–2.0 m 内触发；基线已拒绝且 >2 m → AMBIGUOUS；E3 子例断言 Recovering。
- B-1：抑制层/时长/回退/冻结明确；Snapshot 可回滚；fallback 与纯预测分开报告。
- B-2：E3b 子例在 `||d_P||≤2.0`、单帧 ≤c_max 内；1/2 s 移入 E3c。
- B-3：`evaluate` 预览 + `update` 参数与真实代码一致；base-NIS/monitor 可见；关闭态 0 容差。
- B-6：节点默认 `legacy_fixed` 时不注册 C1/C2；`Config::validate()` 拒绝 enable+Legacy；E2–E5 用 `calibrated_fixed` 并在 manifest 记录。
- B-4：ρ_P=SUSPECT 时用 `v_trust`（非故障源）计算运动一致；正常 AGREE 用共识。
- B-5：c_max 逐帧限幅 + 更新后检查/回滚；输出/Seed 跳变判据。
- N-1/N-2：d_P 用 `v_fused−v_trust` 语义；x-only；y-only AMBIGUOUS。
- N-3：E6 合成 vs 真实审计分开。
- N-4：删除 1.88 m 断言，改 c_max。
- N-5：表补 n/mean；A2 实测；Wheel 参考噪声单列。
- N-6：fitness 诊断化；适用路径写明。
- N-7/N-8/N-9：diagnostics_only 语义、canonical trace、Config::validate。
- N-10：E3 子例 Recovering 断言。
- N-11：fitness 不阻断 C2。
- N-12：整体回滚四元组。
- B4-1：`d_P_init` 取入口帧固定 0.5 s 回溯窗口 `d_P_window`（含检测延迟内漂移）；E3a 入口幅度断言。
- B4-2：`fallback=false` 在 `OPTICAL_FAULT` 下同时 veto Kistler 与 Wheel；断言抑制窗内 Wheel 融合数为 0。
- N4-1–N4-4：shadow 去重键含 `supervisor_only` 且派发早于 `processWheel` 早退；`sim7_quality_reject` 留在 `update` 并与 sim8 互斥；`base_nis` 为标量整体判据、逐通道 monitor 独立；E0 以 `update` 内部线性化为准。

---

## 附录：一句话总结

SIM-8 不新增滤波器、不改前端、不覆盖状态；它用“NDT vs 速度参考 vs ESKF 预测”的三路短时运动增量区分观测异常与预测漂移，用速度源抑制/回退阻止故障继续灌入，用逐帧 ≤c_max 的有界先验修正把已发生的纵向短漂移拉回；稳定绝对偏移、横向故障、>2 m 漂移和单源情形一律 AMBIGUOUS，绝不假装恢复。
