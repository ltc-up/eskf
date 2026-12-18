# SIM-8 设计独立评审

## 0. 评审对象、范围与环境

- 评审对象：`docs/SIM8_DESIGN.md`，907 行，sha256 `213394fe6f937be2201cbae49ae3357152007712425def3de0f7daf81bdda7d2`（未跟踪文件，评审时未改动）。
- 文献底稿：`research/sim8/T8_LITERATURE.md`，464 行，sha256 `50eb4d81b09cdd44ed0622fd4cd021adb281b6e2612ad98b2bd6c476b660c2b3`。
- 仓库：`/home/ltc/flyagle/eskf_localizer`，分支 `codex/i10p3-state-information`，HEAD `114a8260e5f07567d2d941aef3da62c9639f8ac1`。
- 评审性质：独立对抗性技术评审，只读、不修改设计、代码、配置或数据。本文件是唯一新增产物。
- 评审日期：2026-12-09。

实际逐字阅读的代码与证据：

- 观测与滤波：`include/eskf_localizer/measurements/lidar_pose.hpp`、`src/measurements/lidar_pose.cpp`、`include/eskf_localizer/kalman_filter/eskf_filter.hpp`、`src/kalman_filter/eskf_filter.cpp`、`include/eskf_localizer/kalman_filter/eskf_state.hpp`。
- 观测管理：`include/eskf_localizer/manager/lidar_observation_manager.hpp`、`src/manager/lidar_observation_manager.cpp`。
- 回放架构：`include/eskf_localizer/delayed_replay.hpp`、`src/delayed_replay.cpp`。
- 速度链路：`include/eskf_localizer/manager/velocity_input_manager.hpp`、`src/manager/velocity_input_manager.cpp`、`src/state_estimator.cpp`（`submit`/`dispatchVelocity`/`drainVelocity`/`processOptical`/`processWheel`）、`src/adapters/lidar_pose_adapter.cpp`、`src/adapters/output_adapter.cpp`、`src/eskf_node.cpp`。
- 测试：`test/test_lidar_manager.cpp`、`test/test_core.cpp`。
- 先验证据：`docs/SIM6B_RESULTS.md`、`docs/SIM7_RESULTS.md`、`docs/SIM5B_RESULTS.md`。
- 数据：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/scores/normal_quality_motion_design_window.json`（SIM-1 固定输出 `output_0.mcap`，bag 相对窗口 [20,200] s，n=1748 帧）。

评审同时对照了设计声称的数字与上述 JSON、代码常量、文献抽取结论；凡是无法由现有材料闭环的数字，归入第 5 节开放问题，不当作缺陷臆造。

---

## 1. 结论（Verdict）

**REVISE。**

设计的可辨识性骨架是成立的：以 P1（常量绝对偏移不可辨识，必须 AMBIGUOUS）为地基，把可动作范围收窄到“由速度源造成的、方向可归因的、有界漂移”，并用“先验协方差沿可归因方向有界膨胀 + 一次正常 Joseph 更新”代替“覆盖状态/放大 R/直接信任观测”，这三条选择在数学与工程上都比 SIM-7 被撤回的 A2 更诚实；文献映射也与 `T8_LITERATURE.md` 一致，没有把 Lee 的循环证据或 FAR-LIO 的常量协方差当作可直接照搬的结论。因此不是 REJECT。

但设计**按现文无法正确实现、也无法通过它自己定义的验收实验**，存在七处阻断性问题。最严重的是 C2 触发在默认配置下**不可达**：`needs_recovery` 依赖 base-R NIS > `soft_nis_threshold=22.457744`，在固定 R=0.25、P 很小时要求单轴 |r|>2.42 m；而 §4.5/§8.1/§13 把可归因漂移限制在 ≤2.0 m，且该区间内 NIS≤16，于是 `{needs_recovery}` 与 `{归因通过}` 的交集为空，C2 永远不会动作，E3a/E3b 只会测到基线行为。其余六处：`k_suppress` 未定义、故障速度源未被抑制，单次膨胀后立即重新漂移，与 §6.3“不切换主融合源”冲突；E3b 的 +3 m/s × 1 s/2 s 同时越过 2.0 m 归因界、1.88 m 单帧上限和 2.5 m 峰值判据；§9.2 插入点与真实代码不符，`needs_recovery` 所需的 monitor/×25 信息在 `evaluate()` 中不可见，速度抑制又落在 `Snapshot` 之外；运动一致性用被怀疑的 Kistler 自身积分，构成循环证据；1.9 m 单帧修正没有逐帧连续性上限或验收判据，直接进入输出与 Seed 反馈；设计全文未指定 `lidar.mode`，而默认 `LegacyFixed` 根本不执行 `evaluate()/update()` 与 monitor，C1/C2 在 SIM-1 基线配置下是死代码。核验详情见第 2–4 节。

结论：核心思想保留，但需按第 2 节完成阻断修复、按第 3 节修正数字与表述后复审。

---

## 2. 阻断性发现（Blocking）

### B-0　C2 的 `needs_recovery` 在默认配置下不可达，且语义与 C2 的可用域方向相反

- 位置：§5.3 第 414 行（`needs_recovery` 定义）、§4.5 第 300–312 行（`||r_xy||≤2.0`）、§8.1 第 523–526 行（`||d_V||≤2.0`）、§13.2 第 815 行（`max_drift=2.0`）。代码：`include/eskf_localizer/manager/lidar_observation_manager.hpp` 第 24 行 `soft_nis_threshold = 22.457744`；`src/eskf_node.cpp` 第 89 行同值、第 102 行 `lidar.innovation_monitor=false`（默认关闭）、第 265 行读取该开关；`src/kalman_filter/eskf_filter.cpp` 第 9–12 行只有姿态/陀螺/加计上限，**无位置上限**。
- 问题（可由固定 R 直接算出）：
  - 位置通道 `H=I`、`R_pp=0.25`。单轴创新 `r` 的 NIS 贡献为 `r²/(P_pp+0.25)`。令 NIS=22.457744：`P_pp=0.01` 时 `r=√(22.457744×0.26)=2.416 m`；`P_pp→0` 时 `r=2.369 m`。即 `needs_recovery` 的 NIS 路径要求单轴 |r| ≈ 2.37–2.42 m。
  - 但 §4.5 的归因要求 `||r_xy||≤2.0 m`，§8.1 第 8 条与 §13.2 也把 `d_V`/漂移限制在 2.0 m。在 `||r||≤2.0` 时 NIS 最大为 `4.0/(P_pp+0.25)`，`P_pp→0` 时为 **16.0 < 22.457744**；P 越大 NIS 越小。因此在任何“归因会通过”的帧上，NIS 路径**永不**触发。
  - 另一条 `usable==false` 路径要求质量非 Good 或门控失败；在 `||r||≤2.0 m`、物理门 5 m、yaw≤1° 的条件下，`usable` 为真。补充核验：`fixed_reference_gate=true` 默认开启，但它用的仍是 `gates[6]=22.457744`（`lidar_observation_manager.cpp` 第 279–292 行），同样要求 NIS>22.46，即 r>2.42 m；`bounded_xy_inflation` 默认 false（头文件第 25 行）。因此门控路径也不可达。第三条 `R 被 monitor ×25` 路径要求 `monitor.enable=true`，而代码默认 **false**（`eskf_node.cpp` 第 102 行），设计也未把“monitor 必须开启”列为 C2 前提。
  - 于是 `{needs_recovery 为真}` 与 `{§4.5 归因通过}` 的交集为空：C2 在默认配置下**没有任何可达的成功触发**。更根本地，`needs_recovery` 被定义为“基线会拒绝或降权”，但 C2 的目标恰恰是“在基线仍接纳时提前把漂移拉回”；当基线已经拒绝（NIS>22.46 或 ×25）时，创新必然已超出 2.0 m 的归因界，只能 AMBIGUOUS。语义方向是反的。
- 影响：这是机制级的死锁，不是数值调参。E3a/E3b 的 +1/+3 m/s × 0.5/1/2 s 在默认 monitor 关闭时都会落进 `usable=true`、NIS≈1–16 的区间，C2 不动作，所谓“恢复”只是基线正常接纳 LiDAR；实验会“通过”但测不到 C2，或按“恢复≤3帧”判据直接失败。SIM-7 的 +1 m/s 在 20 s 内到约 8.31 m 才触发 PHYSICAL_GATE，也印证短窗内基线是接纳而非拒绝。若实验按仓库默认 `lidar.mode=legacy_fixed` 运行，`evaluate()` 本身都不执行（见 B-6），上述 NIS/×25 讨论更无从谈起。
- 最小修复（必须写入设计）：
  1. 把 `needs_recovery` 改成 SIM-8 自己的“可干预带”，而不是沿用基线拒绝条件，例如：`ρ_P=SUSPECT ∧ 0.10 m ≤ ||d_V|| ≤ 2.0 m ∧ ||r_xy|| ≤ 2.0 m ∧ 基线本帧仍 usable`（即“基线会接纳但预测在漂”正是要干预的对象）。
  2. 若要保留 NIS 形式，必须引入一个**独立的、显著低于硬门**的 `sim8.soft_nis_threshold`（例如 4–8，对应 |r|≈1.0–1.4 m），并明确它不得与 `soft_nis_threshold=22.457744` 混用。
  3. 明确 `monitor.enable` 的取值：若以 ×25 作为触发，必须在设计中要求开启 monitor；若 monitor 关闭，则不得依赖该路径。
  4. E3 每个子例增加“至少一次到达 Recovering/Confirming”的硬断言；未到达者不计入 C2 恢复统计（与 N-10 合并）。
- 如何验证：gtest 直接断言“`||r||=2.0 m` 时 base-R NIS≈15.4<22.457744，故旧定义不触发”；固定回放输出每帧 `usable/monitor_faulted/base_nis/d_V/r_xy`，确认新定义在 0.3–2.0 m 带内触发、在 <0.10 m 或 >2.0 m 不触发。

### B-1　`k_suppress` 未定义、故障速度源未被抑制，单次膨胀不能止住漂移

- 位置：`docs/SIM8_DESIGN.md` §10 第 699 行（`sim8.recovery.k_suppress=5`）、§13.2 第 811 行（“抑制帧数 5 / 0.5 s @10 Hz”）、§5.3 第 408 行（“执行一次膨胀更新”）、§8.2 第 528–536 行、§6.3 第 454 行。
- 问题：参数表和常量表都声明了 5 帧抑制，但 §8.2 的动作只做 `P += βuu^T` 并执行**一次** Joseph 更新，§5.3 的状态机也只写“一次膨胀更新”；全文没有任何地方说明“抑制谁、在哪一层抑制、抑制多久、与 Confirming 如何衔接”。§6.3 还明确“不在 C2 中切换主融合源（把 wheel 灌进滤波器）”，于是抑制在语义上也被堵死。
- 影响：这是机制性问题，不是措辞问题。设 Kistler 偏差 +1 m/s，10 Hz 下每帧把预测多推 0.1 m；一次膨胀把当帧状态拉回后，下一帧 Kistler 仍以 +1 m/s 参与融合，状态继续被推走。以 E3a 的 2 s 子例为例：若恢复在第 1–2 个 LiDAR 帧就发生，之后约 1.8 s 的故障仍会再注入约 1.8 m，峰值必然超过 E3a 的 1.0 m 判据；+3 m/s 时更甚。没有抑制，C2 至多是一次性的“擦掉已经发生的偏差”，不能“恢复并保持”。同时，0.5 s 抑制若实现为“丢弃 Kistler 事件”，在 `VelocityInputManager` 已按 vx≥1.0 m/s 选中 Kistler、且未提交 wheel 事件的情况下，等于该窗口内完全无速度更新；若要退回 wheel，就是 §6.3 禁止的源切换。设计必须显式选择其一。
- 最小修复：
  1. 定义抑制的作用层与语义：建议在 `DelayedReplay::step` 的 Optical 分支内、`josephUpdate` 之前按 `s.sim8_state` 跳过故障源的更新（理由 `SIM8_SUPPRESSED`），持续 `k_suppress` 帧或直到仲裁解除；该分支在 `Snapshot` 内，回放可复现。
  2. 明确“丢弃 Kistler 事件”与 wheel 事件是否同时存在；若上游 `VelocityInputManager` 未提交 wheel 事件，说明抑制期间为纯预测，不得声称“参考用 wheel”。
  3. 说明抑制窗口内 `Watching` 的 `d_V` 累积是否继续、`Confirming` 的 2 帧从抑制结束还是恢复帧起算。
  4. 若坚持不抑制，则删除 `k_suppress`，并把 E3a/E3b 判据改为“故障结束后的残余误差”，不得声称“保持恢复”。
- 如何验证：用固定回放注入 +1 m/s × 2 s，比较“仅一次膨胀”与“膨胀 + 抑制”两条路径下故障结束后 5 s 的 XY RMSE 与峰值；并结合 gtest 对同一事件序列的 `s.sim8_state`/`Estimate` 做回滚一致性比较。

### B-2　E3b（以及 E3a 的 2 s 子例）与 §4.5/§4.6/§8.4 的界自相矛盾

- 位置：§12.3 第 749–750 行（E3a/E3b）、§13 第 784–786 行、§4.5 第 300–312 行、§4.6 第 338–342 行、§8.1 第 523–526 行、§8.4 第 550 行。
- 问题（算术即可证伪）：
  - E3b 声明 Kistler +3 m/s，持续 0.5/1/2 s，判据“峰值 ≤2.5 m；恢复后 ≤基线+0.20 m”。对应累积漂移为 1.5 / **3.0** / **6.0** m。
  - §4.5 要求 `||d_V|| ≤ 2.0 m`、`||r_xy|| ≤ 2.0 m`；§8.1 第 8 条要求 `||d_V|| ≤ 2.0 m`，§8.4 明确 `||d_V||>2.0 m`（+3 m/s 持续 >0.67 s）→ **AMBIGUOUS**。故 1 s、2 s 子例按设计自己的规则必须 AMBIGUOUS，判据却要求“恢复”。
  - §4.6 单帧位置修正上限为 `4.0/(4.0+0.25)×2.0 ≈ 1.88 m`；1 s 的 3.0 m 与 2 s 的 6.0 m 均超过单帧上限，而状态机只允许**一次**膨胀更新，结构上无法闭合。
  - 即便 0.5 s 子例（1.5 m ≤2.0 m、≤1.88 m）可行，其“峰值 ≤2.5 m”也依赖 B-1 的抑制；否则检测延迟与持续注入会把峰值推高。
  - E3a 的 2 s 子例同样：+1 m/s × 2 s = 2.0 m，恰在 §4.5 边界；若恢复早于故障结束，剩余故障仍可把峰值推到约 2 m，超过 E3a 的 1.0 m 判据。
- 影响：E3b 是 C2 的“上界”验收实验；按现文它必然产出 AMBIGUOUS 却要求“恢复 ≤基线+0.20 m”，要么实验永远失败，要么实现者被迫放宽 §4.5/§4.6 的界，二者都会破坏“有界、可归因”的核心承诺。
- 最小修复：把 E3b 限定为 `||d_V||≤2.0 m` 与单帧 ≤1.88 m 可达的子例（例如 +3 m/s × 0.5 s，必要时补 +3 m/s × 0.67 s 边界），把 1 s/2 s 明确移入 E3c 并要求 100% AMBIGUOUS、0 次大重置；E3a 的 2 s 子例要么改为“峰值按故障结束后统计”，要么同样移入 E3c。
- 如何验证：在固定回放上先跑基线，记录每个子例在恢复帧的实际 `||d_V||`、`||r_xy||`、单帧位置变化量，确认落在 §4.5/§4.6 界内；对 1 s/2 s 子例断言 `action=AMBIGUOUS` 且 `Estimate` 未被大范围修改。

### B-3　§9.2 的插入点在真实代码中不存在，`needs_recovery` 的前置信息不可得

- 位置：§9.2 第 629 行（“在 `lidar_manager_.evaluate()` 之后、`lidar_manager_.update()` 之前调用 `onLidar()`”）、§5.3 第 414 行（`needs_recovery` 定义）、§9.1 第 640–643 行（`onLidar` 签名）。
- 代码事实：
  - `src/delayed_replay.cpp` 第 122 行直接调用 `lidar_manager_.update(s.estimate, *p, lidar_, s.lidar_state)`，没有独立的 `evaluate()` 调用点。
  - `src/manager/lidar_observation_manager.cpp` 第 146 行 `update()` 内部才调用 `evaluate(estimate.x, z)`；monitor 的 ×25、`monitor_faulted` 等判定在第 194–265 行内部完成，只通过 `UpdateResult` 的 `monitor_faulted` 暴露。
  - `evaluate()` 返回的 `Decision` 结构（`lidar_observation_manager.hpp`）只有 `quality/reason/usable/base_R/R/inflation_multiplier/robust_applied/projection`，**不含** monitor 状态、×25 是否施加、base-R NIS。
  - `needs_recovery` 按设计定义为 `Decision.usable==false` 或 `R 被 monitor ×25` 或 `base-R NIS > soft_nis_threshold`；后两者在 `evaluate()` 返回时不可见。
- 影响：`onLidar(..., const Decision&, ...)` 无法算出 `needs_recovery`，因此“Watching→Recovering”的关键守卫不可实现；而 ×25 恰恰是“正确 NDT 被 monitor 过度压制”这一主要场景，正是 C2 要处理的帧。按现文实现只能猜或绕过定义。此外，默认 `lidar.mode=legacy_fixed` 下 `DelayedReplay::step` 根本不进入 `update()` 分支（B-6），该插入点在 SIM-1 基线配置中是死代码。
- 最小修复（小改，但必须写进设计）：
  1. 让 `onLidar` 额外接收 `const LidarObservationManager::State&`（其中已有 `monitor_faulted`/`monitor_release`/`monitor_isolated`）以及当前帧的 `base-R NIS`（可在 `evaluate()` 之外由 `LidarPoseObservation::linearize` + `P` 计算，或新增一个只读 `preview()`）。
  2. 把插入点改写为“在 `update()` 内、`evaluate()` 之后、monitor 施加 ×25 之前”，或把 monitor 判定前移到可预览的纯函数；两种方案都要保证关闭态逐位不变。
  3. 明确 `bypass_monitor_scaling` 是作用在 monitor 分支（`d.R *= action_scale`）之前。
- 如何验证：新增 gtest 覆盖“`needs_recovery` 仅在 `usable==false` / 将 ×25 / base-R NIS 超阈值时为真”；对关闭态比较 `UpdateResult`、`Estimate`、`State` 的 0 容差等价；对回放迟到事件比较含 `sim8_state` 的快照回滚一致性。

### B-4　运动一致性参考使用被怀疑的 Kistler 自身积分，C2 的 `ρ_L=GOOD` 前置条件循环

- 位置：§4.3（参考“Kistler `velocity_raw` + Bosch gyro 积分”，第 204–218 行附近）、§5.1（`ρ_L=GOOD` 要求“motion-consistent 最近 2/3 帧”）、§8.1 第 2 条（`ρ_L=GOOD`）、§4.5 第 294 行（`d_V` 用 `v_arb`）、§9.1 第 585–586 行（`State` 同时有 `ref_dp_opt`/`ref_dp_wheel`）。
- 问题：运动一致性若按 §4.3 使用 Kistler 参考，则在“Kistler 故障”这一 C2 主场景中，参考本身也是坏的。以 +3 m/s 为例：0.1 s 内参考多走 0.3 m，而 5–15 m/s bin 的 x 向 4σ 仅 `4×0.02734≈0.109 m`（通用短区间 4σ≈0.24 m），NDT 相对运动会被判“不一致”，于是 `ρ_L` 不是 GOOD，C2 永不触发；+1 m/s 在 5–15 bin 也处于 `0.1 m` 对 `0.109 m` 的边界。设计虽然定义了 `v_arb` 并让 `State` 同时保留两条参考，但正文没有说明 `motion_ok` / `ρ_L` 在 `ρ_P=SUSPECT` 时改用 `ref_dp_wheel`，形成“用坏参考验证 NDT、再用 NDT 验证坏参考”的循环。
- 影响：B-4 直接决定 E3a/E3b 能否触发。按现文，+3 m/s 会在归因之前先被运动一致性否决，实验表现为“永远 AMBIGUOUS”，与 B-1/B-2 叠加后 C2 实际上没有可执行的成功路径。
- 最小修复：在设计中显式规定“当 `ρ_P=SUSPECT` 且已判定某源为错误源时，`motion-consistent` 使用 `v_arb`（Kistler 故障用 wheel）计算；`ref_dp_opt` 仅用于 `AGREE` 与非故障场景”；并把 `Decision.motion_ok` 的参考选择写成可测规则；同时说明 wheel 仅 vx 时 y 向不参与（见 N-2）。
- 如何验证：固定回放注入 +1/+3 m/s，输出每个 LiDAR 帧的 `motion_x/y` 与所用参考；断言 Kistler 故障下改用 wheel 参考后 `ρ_L=GOOD` 的帧足以在 3 帧内进入 Recovering；同时断言正常 AGREE 场景仍用 Kistler 参考且零触发。

### B-5　单帧最多 1.9 m 的位置修正没有逐帧连续性上限，也没有输出验收判据

- 位置：§4.6 第 338–342 行（单帧 1.88 m）、§8.2（一次 Joseph 更新）、§8.3（“避免把状态猛拽”）、§12.3 E5、§13.1。
- 代码事实：`src/kalman_filter/eskf_filter.cpp` 第 9–12 行只对姿态 0.15 rad、陀螺零偏 0.03 rad/s、加计零偏 0.3 m/s² 设上限，位置修正无上限；`out.position_correction` 只记录不裁剪。因此一次膨胀更新产生的 1.35–1.88 m 位置变化会原样进入 `Estimate`、输出话题（`output_adapter.cpp`）和 NDT Seed 反馈。
- 影响：10 Hz 下单帧 1.35–1.88 m 对应约 13.5–18.8 m/s 的表观位置跳变（实车 19.3 Hz 约 26–36 m/s）。这会在下游控制/规划产生不连续，并通过 Seed 反馈改变下一帧 NDT 的初始猜测；SIM-7 已证明 Seed 反馈可把 NDT 推入错误盆地。E5 只约束 XY RMSE ≤1.5×基线与“无 >5 m 外溢”，**没有**约束相邻输出帧的最大跳变或 Seed 跳变，故该风险不会被验收捕获。
- 最小修复（择一，并在设计中写死）：
  1. 给恢复帧加逐帧输出限幅/衰落（例如 10 Hz 每帧位置修正 ≤0.5 m，19.3 Hz 按 dt 缩放），把剩余修正分摊到后续 2–3 帧的正常更新；
  2. 或把 `β` 的取值约束到“单帧修正 ≤ 连续性上限”，相应放宽 E3a 的“≤3 帧”或改为多帧恢复；
  3. 在 E5/§13 增加“相邻 10 Hz 输出位置最大跳变 ≤ 阈值、Seed 最大跳变 ≤ 阈值”的硬判据，并说明产品是否接受单帧 1.9 m 阶跃。
- 如何验证：固定回放记录相邻输出帧 `||Δp||` 与 Seed `||Δseed||`，对恢复帧断言 ≤ 设计阈值；对 E5 闭环同时报告最大跳变。

### B-6　设计未指定 `lidar.mode`，默认 `LegacyFixed` 下 C1/C2 所在的 `evaluate()/update()`、monitor 与 fitness 分支根本不执行

- 位置：设计 §7.1 第 465 行只在“现有链路”里把 `CalibratedFixed/QualityAdaptive` 作为括号注记，§6–§12 从未给出实验应使用的 `lidar.mode` 参数（检索 `lidar.mode` / `legacy_fixed` 无匹配）；§7.1 却把整条 `update → 物理门 → fitness → NIS → Joseph` 称为“现有链路（不改）”。§7.2 相对 fitness、§7.3 monitor 早释放、§9.2 插入点均以 `evaluate()/update()` 为载体。
- 代码事实：
  - `include/eskf_localizer/manager/lidar_observation_manager.hpp` 第 9 行 `enum class Mode { LegacyFixed, CalibratedFixed, QualityAdaptive }`，第 13 行 `Mode mode = Mode::LegacyFixed;`。
  - `src/eskf_node.cpp` 第 76 行默认 `lidar.mode = "legacy_fixed"`；第 222–225 行只有显式传入 `calibrated_fixed` / `quality_adaptive` 时才切换，其余一律 `LegacyFixed`。
  - `src/delayed_replay.cpp` 第 118–140 行：只有 `mode != LegacyFixed` 才走 `lidar_manager_.update()`；`LegacyFixed` 走 `lidar_.linearize()` + 物理门，**不调用 `evaluate()`、不运行 monitor、没有质量分级/×25/相对 fitness**。该分支的注释明确写着这是“SIM-1 baseline”的活动路径。
- 问题：设计把 C1 的“相对 fitness 分类”“monitor 早释放”和 C2 的 `onLidar()` 都挂在 `evaluate()/update()` 上，却从未规定实验使用哪个 `lidar.mode`。§12.1 第 731 行声明“沿用 SIM-6B/SIM-7 的固定观测回放”，而代码注释与 `docs/SIM7_RESULTS.md` 第 55 行都表明 SIM-7/SIM-1 的活动路径就是 `LegacyFixed`；仓库默认 `config/eskf_localizer.yaml` 第 13 行也是 `mode: legacy_fixed`。按此配置，上述机制全部不执行，B-3 指出的插入点更是死代码。若为了跑通 E3 而切到 `calibrated_fixed`/`quality_adaptive`（仓库中只有 `config/i8p2_R1/R2/R3.yaml` 使用），则 E0/E1 所谓的“与原基线逐位一致”就不再是同一配置的比较；若基线也切 mode，那就不是 SIM-1 原基线。E0–E6 的实验配置因此在设计层面未闭合。
- 影响：这不是实现细节，而是实验有效性。评审与复现者无法从设计判断 C1/C2 是否真的被执行；E3 可能“通过”而实际只测到 `LegacyFixed` 的普通接纳，或 E0 的逐位一致在切换 mode 后失效。它还会掩盖 B-0/B-3：即使修好 `needs_recovery` 与插入点，默认路径仍不调用它们。
- 最小修复（写进 §10 与 §12）：
  1. 显式给出实验的 `lidar.mode`，推荐 `calibrated_fixed` 或 `quality_adaptive`，并说明相对 fitness/monitor 只在哪个 mode 生效。
  2. 明确 E0/E1 的比较口径：要么基线也在同一 mode 下重放（并承认这不是 SIM-1 原始 `legacy_fixed` 输出），要么分成 A 组（`legacy_fixed` 只做不回归）与 B 组（切 mode 做 SIM-8 机制），两组不得混报。
  3. 若要求默认配置也能动作，必须在 `DelayedReplay` 的 `LegacyFixed` 分支为 C2 定义等价插入点（在 `fusion_.update` 之前），不能只写 `update()` 内部。
- 如何验证：回放 trace 记录 `lidar.mode`、每帧是否进入 `update()`、`evaluate()`/monitor 计数；对 E3 断言 `update()` 调用次数等于 LiDAR 帧数；对 E0 断言基线与机制配置一致且关闭态 0 容差（`UpdateResult`、`Estimate`、`State` 全等）。

---

## 3. 非阻断性发现（Non-blocking）

### N-1　`d_V` 的定义在 §2.6 与 §4.5 不一致（`v_fused` 对 `v_fault`），低速档位下语义错误

- 位置：§2.6 P2 第 176 行（`v_fused − v_arb`）与 §4.5 第 294 行（`v_fault − v_arb`）。
- 说明：两者仅在“故障源恰是被融合源”时相等。`VelocityInputManager` 在 vx<1.0 m/s 时选 wheel；因此 0.8 m/s 下若 optical 卡死（E6 场景），被融合的是 wheel（正确），预测不漂移，而 §4.5 的 `v_fault−v_arb` 会算出一条非零方向，与真实状态误差不对应，`cos(r,d_V)` 归因必然失败。
- 最小修复：统一为实际预测误差 `∫R(v_fused−v_arb)`，并增加“故障源不是当前融合源”的独立分支（只监视、不进入 C2）；或明确 C2 只在故障源等于融合源时启用。

### N-2　`μ_y` 使用不存在的 `v_{y,wheel}`，y 向仲裁与恢复缺少独立证据

- 位置：§4.4 第 275 行（`μ_y=mean(v_y,opt − v_y,wheel)`）、§6.1（wheel 仅提供 `v_x`）、§4.5（“`v_y` 置 0 并禁用 y 通道”）。
- 说明：wheel 无 y 通道，`v_{y,wheel}` 无定义；把 `μ_y` 写成“分歧”会把光学的绝对 vy 误当成分歧量。当前可独立交叉验证的只有 vx。更严重的是：y-only 的 Kistler 故障**必须判 AMBIGUOUS，不能修正**——wheel 参考没有 y，`d_V,y` 只能来自 NDT-vs-optical，这又是循环证据；若按 §6.2 把 wheel 参考的 `vy` 置 0 再代入 §4.5 的 2D `d_V`，真实 y 漂移可能被误当成“故障方向”而被膨胀修正。§4.6 的 2D `u` 会让读者误以为支持 y 恢复。这不是致命问题，因为主要案例（+vx）不受影响。
- 最小修复：把仲裁/归因/膨胀方向限定为 body x（`d_V` 的 y 分量强制 0，`u` 只取 x），或在正文显式声明“y 向（含 y-only Kistler 故障）一律 AMBIGUOUS、不修正”。

### N-3　E6 把实车 Loop7 的输出异常当成输入故障，验证对象不成立

- 位置：§12.1 第 736 行（Loop7 `twist_from_ins` 恒 0）、§12.3 第 754 行（E6）、§15 第 888 行（“用 Loop7 固定回放验证 OPTICAL_STUCK”）。
- 代码事实：`topics.twist_compat = localization/twist_estimator/twist_from_ins` 由 `src/adapters/output_adapter.cpp` 发布，是估计器的**输出**，不是 ESKF 的输入；ESKF 的速度输入是 `/sensor/kistler/measurement` 与 `/vehicle/eav26_bsu/wheels_speed`（见 `src/eskf_node.cpp`）。
- 说明：真实 Loop7 的“`twist_from_ins` 恒 0”是输出/下游异常，根因设计已注明“未确认”。E6 若在离线 bag 上把 Kistler 输入置 0，那是合成故障，不是 Loop7 原始故障；若 Loop7 bag 中 Kistler 输入本身并未置 0，则 OPTICAL_STUCK 在真实 Loop7 回放上不会触发。因此“用 Loop7 固定回放验证 OPTICAL_STUCK”按现文不成立。
- 最小修复：把 E6 明确写成“合成零速光学的固定回放类比”，删除“验证真实 Loop7”的表述；另做一次真实 Loop7 的输入审计（Kistler 是否真的为 0），把结果写入开放问题。E6 还应按协调要求补齐三组对照：生产 EKF（`/home/ltc/flyagle/auto-eagle` 只读）/ 当前 ESKF / 当前 ESKF + `kistler.reliability_first_low_speed=true`（该参数存在于 `src/eskf_node.cpp` 第 67、213 行，默认 false），并说明三者差异；E6 的“OPTICAL_STUCK 0.5 s 内识别”只能在合成注入上成立，不能外推为实车 Loop7 复现。

### N-4　1.88 m 不是严格上界，只是单轴一阶估计

- 位置：§4.6 第 338–342 行。
- 说明：`β/(β+R_pp)·||r||` 假设增益只由“膨胀后的该轴方差 + R”决定，忽略了基础 `P` 的既有方差与位置-姿态/速度交叉项，也未考虑 Joseph 更新对位置的间接影响。数值上在 `P_pp` 很小时近似成立，但把它写成“单帧最大位置修正/最多拉回约 1.9 m”过强；它还是 E3b 峰值判据的隐含依据。
- 最小修复：改称“一阶估计/约 1.9 m”，并补一个用真实 `P`（含交叉项）算出的数值检查或断言。

### N-5　关键阈值所依赖的数据在 5–15 m/s 档位样本少且有非零偏置；A2 的 `N_eff≈10` 未证实

- 数据事实（同一 JSON）：
  - 5–15 m/s bin：`n=109`（short/medium 均 109），远少于 >15 m/s 的 1322/1362；表中 x 向 std 0.02734/0.03146，y 向 std 0.07328/0.13244，但 y 向**均值 −0.09629 / −0.19475 m**，而设计 §2.3 的 bin 表只列 std、不列均值。
  - Kistler−wheel：mean **+0.06294**，std 0.24276，P95 0.4499，P99 0.6566，|diff| P99 1.0158，>0.5 m/s 占 **5.58%**，wheel<0.1 且 Kistler>0.5 为 **0.00%**（与 §2.4 完全一致）。
  - fitness：n=1748，mean 0.12820，std 0.07033，P50 0.11486，P95 0.17273，P99 0.51515，max 0.96222，>4.2/>20.5 均为 0%（与 §2.2 一致）。
- 说明：`k_motion=4.0` 用的是**零均值**假设，但 5–15 bin 的 y 向系统偏置达 −0.10～−0.19 m；4σ 虽仍覆盖，但裕量被系统性吃掉，且该 bin 仅 109 点。速度门 0.30 m/s 的“3.9×”来自 `0.30/0.077`，其中 0.077 是 `0.243/√N_eff`、`N_eff≈10` 的**估计**，JSON 只给了逐样本 std，未给窗口均值分布；再叠加 Kistler−wheel 的系统 +0.063 m/s，有效裕量约 3.1σ 而非 3.9σ。此外 σ 表是 Kistler 参考；一旦改用 wheel 参考（Kistler 故障），轮速滑移噪声不同，不能直接复用。
- 最小修复：在 §2.3/§2.4 表补 n 与 mean；对 5–15 bin 说明偏置来源或改用中位数/去偏；对 A2 给出 N_eff 的实测（自相关或直接窗口均值分布），并对 wheel 参考单独给噪声；否则在 §13 明示这些阈值仅适用于 Kistler 参考、10 Hz、>15 m/s 主导的数据。

### N-6　相对 fitness 的 100 帧窗口与 6/9 阈值是 10 Hz、LidarMatch 注入路径专属

- 位置：§7.4 第 488–497 行、§13.2 第 818 行、§14.1。
- 说明：100 帧在 10 Hz 为 10 s、在实车 19.3 Hz 为约 5.2 s；前 100 帧冷启动期间相对门不生效。更关键的是实车 Loop8 走 `/localization/ndt_pose`，**没有** LidarMatch 元数据（设计 §2.2 已承认），所以相对 fitness 只对注入的 LidarMatch/仿真路径有意义，不能写成实车通用证据。z=6/9 未在正常窗口实测（A4 已标），JSON 的 P99=0.515 与 mean+6σ≈0.55 接近，说明“6σ”在重尾下并不遥远。
- 最小修复：在 §7.4/§13 明示适用路径与频率，并补一段正常窗口的 z 分布/0 触发审计（这本来就是 A4 要求）。

### N-7　`diagnostics_only` 语义未定义，且默认值与 `enable=false` 组合有歧义

- 位置：§10 第 682–684 行。
- 说明：默认 `enable=false, diagnostics_only=true`；`enable=false` 时所有调用立即返回，`diagnostics_only` 实际无意义。设计未定义 `diagnostics_only=true` 时到底记录什么、是否绕过 `enable`。
- 最小修复：定义 `diagnostics_only` 仅在 `enable=true` 时生效，或删除该键。

### N-8　E0 的“trace sha256 完全相同”需要规范化的序列化

- 位置：§5.4 第 420–426 行、§12.3 E0、§13.1。
- 说明：若 trace 包含 wall-clock、指针、未初始化 padding 或非确定性浮点格式化，sha256 会假失败。需规定 canonical 字段顺序、数值格式与禁用字段。
- 最小修复：在 §12.1 的 `run_sim8.py` 说明中给出 trace schema 与序列化规则。

### N-9　新增参数的合法性校验未定义

- 位置：§10 第 682–707 行。
- 说明：现有 `LidarObservationManager::Config::validate()` 会对非法尺度抛异常；新增 `k_suppress`、`beta_max_m2`、`attribution_cos`、`orth_tol_m`、`min_dv_m`、`max_drift_m`、`fitness_window` 等没有对应校验（例如 `k_suppress=0`、`beta_max<0`、`cos>0`、`window<2`）。
- 最小修复：在 `Sim8RecoverySupervisor::Config` 增加与现有风格一致的 `validate()`，并在构造/参数解析处调用。

### N-10　E3a 的 0.5 s 子例可能根本不触发 C2（`needs_recovery=false`）

- 位置：§12.3 E3a、§5.3 第 414 行 `needs_recovery`。
- 说明：+1 m/s × 0.5 s 仅 0.5 m 漂移；在 `P_pp≈0.01`、`R=0.25` 下 NIS 约 `0.25/0.26≈1`，远低于 22.46，物理门 5 m 也远未触及，`usable` 为真；若 monitor 的 delta 阈值未触发，则 `needs_recovery=false`，C2 不动作，基线正常吸收，实验“通过”但没有测到 C2。需在实验前用基线回放确认每个子例确实进入 Recovering，否则 E3a 应重标为“基线安全”而非“C2 恢复”。
- 最小修复：为每个 E3 子例记录并断言 `sim8_phase` 至少一次到达 Recovering/Confirming；未到达的子例不计入 C2 恢复统计。

### N-11　§7.4 的 fitness 拒绝方向与“问题 1(a) 正确位姿被 fitness 误判”冲突

- 位置：§1.1 第 1 条 (a)（第 27–33 行）、§7.4 第 488–497 行、§5.1（`ρ_L=GOOD` 要求“fitness 相对检验未判 Suspect”）、§5.2（SUSPECT/SUSPECT → AMBIGUOUS）。
- 说明：设计把“正确 NDT 被错误降权/拒绝”的第一个原因写成“fitness 质量分类误判”，但 §7.4 又新增 `z_f>6` Suspect、`z_f>9` Reject。若启用，一个**正确但 fitness 异常**的位姿会被判 SUSPECT（ρ_L≠GOOD）；若此时同时存在短时速度故障（ρ_P=SUSPECT），按 §5.2 进入 SUSPECT/SUSPECT → AMBIGUOUS，C2 无法恢复这个“高 fitness + 预测漂移”的目标组合。也就是说 §7.4 的符号与问题 1(a) 相反：它把“fitness 异常的正确位姿”进一步推离恢复。
- 影响：§7.4 默认关闭，故不是死锁；但它被列为 C1 机制，一旦启用会抵消 C2 在目标组合上的作用，且与设计自己的问题陈述矛盾。
- 最小修复：把 §7.4 明确降为 **diagnostic-only**（只记录，不改变 `ρ_L`/`usable`/是否更新）；或规定“fitness-Suspect 只可降权、不得否决已通过速度归因的 C2”；并在 §7.6 动作表补充该顺序。增加用例“高 relative fitness + 合法速度归因 → C2 仍可恢复”，或明确声明该组合设计上就是 AMBIGUOUS（若后者，则应在 §1.1 承认 §7.4 不解决 (a)）。

### N-12　膨胀更新被拒时，除 `P`/`Estimate` 外还必须回滚 `LidarObservationManager::State`

- 位置：§8.2 第 534–535 行（“恢复更新前的 P 与状态”）、§9.2 第 629 行。代码：`src/manager/lidar_observation_manager.cpp` 第 144–270 行。
- 说明：`update()` 在返回前会写 `s.last_stamp_ns`、`s.phase=PendingRecovery`、`s.confirmations=0`、`s.awaiting_good_recovery=true`、`s.recovery_requested`、`s.rejected_good`，以及 monitor 的 `monitor_last/monitor_faulted/monitor_isolated/monitor_release/monitor_stamp_ns`。§8.2 只说“恢复更新前的 P 与状态”，未说明这里的“状态”是否包含 `lidar_state`。若只还原 `Estimate`，被拒绝的试探更新仍会污染 phase/monitor，导致后续帧决策与确定性回放不一致。
- 影响：这是实现正确性问题；由于 `Snapshot` 已包含 `lidar_state` 与 `sim8_state`，技术上可整体还原，但设计必须写清楚，否则实现者很可能只还原 `P`。
- 最小修复：规定在试探更新前保存完整 `Snapshot`（`estimate` + `held` + `lidar_state` + `sim8_state`），拒绝时整体还原；或让 `update()` 接受一个 `const State&` 与输出 `State` 的分离接口。增加 gtest：被拒的膨胀更新后，`lidar_state` 与 `sim8_state` 与更新前逐字段相同（0 容差）。

---

## 4. 已核验通过的检查（含证据）

1. **§4.2 残差与雅可比与代码逐项一致。** `src/measurements/lidar_pose.cpp` 中 `residual.head<3>() = z.p_base − (x.p − x.R*lever_)`、`residual.tail<3>() = so3Log(x.R.transpose()*z.R_base)`、`H(0,0)=I`、`H(0,6)=x.R*skew(lever_)`、`H(3,6)=I`；`R = diag(0.25×3, (1°)^2×3)`；`nis_limit = 22.457744`。与 §4.2 文字完全对应。

2. **NIS 门、物理门、固定 R、哨兵阈值与代码一致。** `eskf_filter.cpp` 的 NIS 门在超限时早返回 `NIS_GATE` 且不改状态；`LidarObservationManager` 固定 R=0.25/(1°)²；物理门 5 m/5°；`lidar_pose_adapter.cpp` 哨兵为位置 ≥100 m²、姿态 ≥50 rad²。§7.1/§7.2 的描述属实。

3. **Joseph 与重置、修正上限的现状描述属实。** `eskf_filter.cpp` 使用 Joseph + `resetJacobian`，姿态 0.15 rad、陀螺 0.03 rad/s、加计 0.3 m/s² 上限，且**没有**位置上限；§4.6 第 333 行“位置无上限但由 β_max 与创新上限约束”与代码一致（其后果见 N-4/B-2）。

4. **`DelayedReplay` 的快照/回滚骨架真实存在，扩展 `sim8_state` 在结构上可行。** `include/eskf_localizer/delayed_replay.hpp` 的 `Snapshot { Estimate estimate; ImuSample held; LidarObservationManager::State lidar_state; }`；`step()` 为 `const`；`src/delayed_replay.cpp` 的 Optical/Wheel 事件确实作为事件进入有序历史并参与后缀重放；`ingest()` 在 `DEFERRED_IMU_GAP`/`FORWARD_HORIZON` 时会恢复被位移的 suffix 快照。把 `sim8_state` 放入 `Snapshot` 的可行性成立（但 B-3/B-1 指出的插入点与抑制层仍需修正）。

5. **关闭态逐位不变的思路可行，前提是默认全关。** 通过 `enabled()` 立即返回、`update(..., bypass_monitor_scaling=false)` 默认值、`SentinelPolicy::Reject` 默认值，可以做到不读 `sim8_state`、不改 `P/R/monitor`；这与 §5.4 一致。但 B-3 指出的插入点若实现不当会破坏该性质，需测试兜底。

6. **速度选择/抑制的现状与设计引用一致。** `velocity_input_manager.hpp`：`kWindowNs=100 ms`、`kKistlerLowSpeedMps=1.0`、`reliability_first_low_speed_` 默认 false；`state_estimator.cpp` 的 `processWheel` 仅在 `kistler_x_fused` 时抑制 wheel（“跟随实际融合的 Kistler”）。§13.2 的“速度窗口 100 ms、低速规则 1.0 m/s”属实。

7. **§2.2 fitness 数字与 JSON 完全一致。** n=1748；mean 0.12820、std 0.07033、P50 0.11486、P90 0.14782、P95 0.17273、P99 0.51515、max 0.96222；`fitness/score` 逐字节相同；correspondences 可用率 0%；4.2/20.5 触发率 0%。§2.2 的结论（单标量、绝对阈值不触发、只能作相对弱证据）成立。

8. **§2.3/§2.4 的残差与分歧统计与 JSON 一致。** 短区间 x/y/yaw std = 0.060638/0.064744/0.000449；中区间 0.065526/0.128553/0.000508；Kistler−wheel mean +0.06294、std 0.24276、P95 0.4499、P99 0.6566、|diff| P99 1.0158、>0.5 m/s 5.58%、wheel<0.1 且 Kistler>0.5 为 0.00%。§2.4 的“逐样本不可判、窗口均值可弱仲裁”成立。（5–15 bin 的偏置问题见 N-5。）

9. **`k_motion=4.0` 的推导与数据量级相符。** 设计称短区间 P99/σ 为 3.58–3.62、中区间 y 为 3.28、max/σ 4.74；这一量级与 JSON 的 std/P99 关系一致（例如短 x 0.15997/0.060638≈2.64，短 y 0.23306/0.064744≈3.60，中 y 0.42164/0.128553≈3.28），4.0 的裕量选择可接受。

10. **0.30 m/s 门槛的算术一致（但依据见 N-5）。** `0.30/0.077≈3.9`；`0.077≈0.243/√10`。数字自洽，只是 `N_eff≈10` 是假设而非实测。

11. **文献映射与 `T8_LITERATURE.md` 一致，没有误述。** 设计 §3 正确标注：Lee 的 `Δ` 可信度是循环证据、`ε/δ` 语义未核实、Table VI 未复跑，仅“借思想”；FAR-LIO 的 0.60/0.0015（约 4 s）R 斜坡被拒绝作默认；均值位置方差 <0.05 才覆盖状态被拒绝；correspondences 0% 不可用；仓库未文档化的 wheel/vehicle handler 不可追溯。与 T8 的结构性结论（只有注册内部质量、短时运动一致性、时间持续性三类非循环证据）一致。

12. **§6.2 的“分歧阈值/唯一错误源”分类与 §6.3 的“不切换主融合源”方向正确。** 这与 SIM-7 教训（共享输入、最小创新选赢家不可用）一致；问题只在实现细节（B-1/B-4/N-2）。

13. **E0–E6 与 §12.6 的“唯一小网格”设计纪律正确。** 只扫描归因余弦 κ∈{0.70,0.80,0.90}、不扫其他常量、E5 在 E0–E4 之后、E6 只做固定回放、GT 只离线——这些都符合 SIM-7 的纪律，是正确的。

14. **目标与验收的“不假装恢复”立场正确。** §14.2/§15 明确绝对分支错误、纯 IMU 漂移、>β_max、单源、yaw>1° 均 AMBIGUOUS；这与 P1–P4 一致，是设计最值得保留的部分。

---

## 5. 需要数据回答的开放问题

- Q-1（A3）：实车 Loop8 `/localization/ndt_pose` 的协方差是“未填充哨兵”还是“真实大不确定度”？若为后者，§7.2 的 `SubstituteCalibratedR` 会过度信任。需读 Loop8 bag 中的协方差分布。
- Q-2（N-3）：真实 Loop7 的 Kistler 输入是否本身为 0，还是只有 `twist_from_ins` 输出为 0？需审计 `/sensor/kistler/measurement` 与 `/sensor/kistler/status` 在 19.18 s 窗口内的值。
- Q-3（N-2）：是否存在任何可用的横向（y）独立参考？当前 wheel 仅 vx。没有则 C2 必须声明 x-only。
- Q-4（N-5）：0.5 s 窗口均值的实际分布（自相关/`N_eff`）在 10 Hz 与 19.3 Hz 下各是多少？wheel 参考下的噪声/滑移分布是多少？
- Q-5（N-10）：+1/+3 m/s × {0.5,1,2} s 的注入在基线上是否真的触发 `needs_recovery`（即 baseline 会拒绝或 ×25）？需在固定回放上先跑基线并记录 `usable/monitor_faulted/base_nis`。
- Q-6（N-5）：5–15 m/s bin 的 y 向均值 −0.10～−0.19 m 是区间内旋转模型误差、标定偏置还是样本偶然？需更多数据或分段复核。
- Q-7（N-6）：正常 180 s 上相对 fitness z 的实际触发数（A4 要求 0）与 100 帧冷启动的影响。

---

## 6. 复审清单

- [ ] B-0：`needs_recovery` 已改为可达的 SIM-8 干预带（或引入显著低于 22.457744 的独立 soft NIS），不再要求“基线已拒绝”；monitor 默认关闭下的可达性已说明；E3 每个子例断言至少一次到达 Recovering/Confirming。
- [ ] B-1：`k_suppress` 已在设计中有明确位置、作用层、持续时间与状态机衔接；或已删除并改写 E3a/E3b 判据；抑制与 `VelocityInputManager` wheel fallback 的冲突已说明；抑制状态在 `Snapshot` 内可回滚。
- [ ] B-2：E3b 子例全部满足 `||d_V||≤2.0 m` 且单帧 ≤1.88 m；1 s/2 s 已移入 E3c 并要求 AMBIGUOUS；E3a 2 s 的峰值统计口径已明确。
- [ ] B-3：`onLidar` 能取到 monitor 状态与 base-R NIS；插入点与实际 `update()` 调用点一致；`bypass_monitor_scaling` 作用位置明确；关闭态 0 容差等价测试已定义。
- [ ] B-4：`motion-consistent` 在 `ρ_P=SUSPECT` 时显式使用 `v_arb`（Kistler 故障用 wheel），不再用故障源自证；正常 AGREE 仍用 Kistler 参考。
- [ ] B-5：恢复帧已有逐帧位置修正上限/衰落，或产品明确接受 1.9 m 阶跃；E5/§13 增加相邻输出与 Seed 最大跳变判据。
- [ ] B-6：§10/§12 已显式给出实验 `lidar.mode`；E0/E1 的比较口径（同 mode 基线 vs 分组）已说明；若要求默认 `legacy_fixed` 也能动作，已在 `LegacyFixed` 分支定义 C2 等价插入点；回放 trace 记录 mode 与 `update()` 入口计数。
- [ ] N-1：`d_V` 统一为 `v_fused−v_arb`，并增加“故障源≠融合源”的只监视分支（含 0.8 m/s E6）。
- [ ] N-2：y 向仲裁已删除或已给出独立参考；C2 恢复方向已限定。
- [ ] N-3：E6 已重标为合成类比；真实 Loop7 输入审计已列入开放问题/结果。
- [ ] N-4：1.88 m 已改称一阶估计，并补真实 `P` 数值检查。
- [ ] N-5：§2.3/§2.4 表补 n 与 mean；A2 的 `N_eff` 有实测；wheel 参考噪声单列。
- [ ] N-6：相对 fitness 的适用路径/频率/冷启动已写明，正常窗口 0 触发已审计。
- [ ] N-7：`diagnostics_only` 语义已定义。
- [ ] N-8：E0 trace 的 canonical 序列化规则已写入。
- [ ] N-9：`Sim8RecoverySupervisor::Config::validate()` 已定义并被调用。
- [ ] N-10：每个 E3 子例已断言至少一次到达 Recovering；未到达者不计入 C2 统计。
- [ ] N-11：§7.4 已降为 diagnostic-only，或明确“fitness-Suspect 不得否决合法速度归因的 C2”；高 fitness + 速度漂移的组合结果已声明。
- [ ] N-12：膨胀更新被拒时整体回滚 `estimate`+`held`+`lidar_state`+`sim8_state`，并有 0 容差 gtest。
- [ ] 所有新增数字（阈值、时间、n）均可在 `SIM-8/scores/normal_quality_motion_design_window.json` 或固定回放 trace 中复算，且报告了 n 与均值。
- [ ] 关闭态逐位不变、回滚含 `sim8_state` 的确定性、monitor 绕过语义三项 gtest 已列在 `test/test_lidar_manager.cpp` / `test/test_core.cpp` 的具体用例中。

---

## 附：本评审明确未做的事

- 未修改 `docs/SIM8_DESIGN.md`、任何源码、配置、测试或数据。
- 未运行新实验、未生成大文件、未写入外置卷。
- 未把任何无法由代码/JSON/文献闭环的数字当成缺陷；这类项已列入第 5 节开放问题。

---

# 第二轮独立评审（v2 设计）

## 7. 结论与范围

- 评审对象：修订后的 `docs/SIM8_DESIGN.md`（v2，含 d_P_rem、C1c 双触发、base_nis、影事件、corr_total 等）。
- 结论：**REVISE**，不 REJECT。总体方向（P1–P6、三路运动归因、有界逐帧修正、不可辨识即 AMBIGUOUS）成立；第一轮 B-0（干预带可达性）与 B-6（实验 `lidar.mode` 与激活）确认关闭。B-1–B-5 部分或残留未闭。
- 评审仍为只读；本轮只新增本节记录，不改设计/代码。

## 8. 第二轮阻断项与处置

| 编号 | 阻断问题 | 事实依据 | 处置（设计改动） | 状态 |
|---|---|---|---|---|
| R2-1 | V1 检测/回退不可达：`VelocityInputManager` 在回放前已抑制 Wheel，且光学仅选 y 时上游不提交 x 事件，监督器看不到原始源 | `velocity_input_manager.cpp` `ingestWheel` 返回 `wheel_suppressed_by_kistler` 且不产事件；`state_estimator.cpp` `processWheel` 早返回 | §6.3 影子 raw tap：`WheelVelocityMeasurement`/`OpticalVelocityMeasurement` 增 `supervisor_only`；`processOptical/processWheel` 在抑制时仍以同一 Header 时间派发影子事件；`DelayedReplay::step` 只喂监督器并返回 `SIM8_SHADOW_ONLY`，不改融合/Estimate/lidar_state；按 `(source,stamp_ns)` 去重；影子事件进 Snapshot/回放；`setOpticalVeto` 语义补全 | 已修 |
| R2-2 | P5/C1c 在 Recovering 期间使用冻结 `d_P`，而 C2 缩小残差，导致归因失败/自锁；+1 m/s×1 s 的 `d_P=1.5` 无法到 Confirming | §4.5 冻结 `d_P` 与 §8.2 逐帧修正冲突 | §4.5 引入 `d_P_rem=d_P_init+ΣΔp_C2`：入口只用 `d_P_init`，Recovering/Confirming 的残差解释/方向/停止用 `d_P_rem`；Recovering/Confirming 内禁用 C1c；锚点冻结条件改为 ρ_P→SUSPECT 前最后一帧或 C1c 首次跳变 watch | 已修 |
| R2-3 | AGREE 场景下 C1c 用 `d_P` 判 hold，构成循环，共同模式速度偏置可错误扣留正确 NDT | §7.5 原解释器以 d_P 为主 | §7.5 拆为触发 A（唯一源 + `!explanation_ok(d_P)`）与触发 B（跳变，独立于 d_P：`|‖r_k‖−‖r_{k−1}‖|>0.50` 或 `‖e_L^cons‖>0.50 ∧ motion_ok(e_E^cons)`）；d_P 仅用于释放；hold 只记诊断，不推进 `last_stamp/phase/anchor/d_P`；hold 上限 2.0 s 后 AMBIGUOUS；E4d 覆盖共同模式 | 已修 |
| R2-4 | E3c 自相矛盾：+3 m/s×1/2 s 不能保证 0 次 C2；20 s 质量拒绝“≤5 m”与 SIM-7 A20 实测 6.45 m 冲突；`sim7_quality_reject` 对预览不可见 | §12.3 原判据与 §8.1 界冲突；SIM-7 A20 数据 | E3c 改为：+3 m/s 1/2 s → `SEVERE_DISAGREEMENT`、0 次 C2、只报告；20 s 质量拒绝 → 0 次 C2、0 次大重置、报告基线漂移（删除 ≤5 m 通过线）；`sim7_quality_reject` 仅质量拒绝实验开启并在 `evaluate` 生效 | 已修 |
| R2-5 | `raw_model_nis` 是 monitor ×25 后的 NIS，不能作为旁路依据，否则会错误旁路并接纳大创新 | `update()` 先 `full.R=d.R`，monitor 后 `d.R*=25` | §7.3 定义 **base-R NIS** 用 `decision.base_R` 在 monitor 前计算；`update()` 新增 `out.base_nis` 并独立复核 `≤soft_nis`；`raw_model_nis`（×25 后）与 `raw_nis`（fixed-reference）均明确不可用；旁路同时撤销本帧 `monitor_isolate`，trace `_SIM8_BYPASS` | 已修 |
| R2-6 | 缺少累计修正上限；`Δp`/输出连续性/Seed 跳变未定义 | §8.2 仅逐帧 c_max | §4.6/§8.2 增 `corr_total=Σ‖Δp_C2‖≤2.0 m`，达上限立即 AMBIGUOUS；§13.1 新增累计修正验收行；输出连续性改为修正量 `‖p_post−p_prior‖≤1.05·c_max` 与二阶差分，不再约束原始相邻位置差（正常 30 m/s 下约 3 m/帧）；Seed 反馈列为实测项 | 已修 |
| R2-7 | E2b/E3d 的高 fitness 旁路永不执行：SIM-1 配置 `fitness_backend=''`，质量分类不运行 | `research/sim1/eskf_sim.yaml`；`evaluate` 仅在 backend 匹配时分类 | E2b/E3d 配置设 `fitness_backend=ndt_omp`，并在 manifest/trace 记录 backend；其余实验留空 | 已修 |

## 9. 第二轮非阻断项

13 项非阻断意见集中在：阴影事件的去重与回放确定性、`d_P_rem` 的符号/方向选取、`corr_total` 与 `β` 上限的组合、E4a/E4b 改用跳变触发后的判据表述、E3a/E3b 只对 B5 断言 C2、trace 增加 `base_nis/shadow/d_p_init/d_p_rem/corr_total`、以及 §13 验收表的指标分别报告。上述均已按最小改动写入 v3 设计；未引入新参数扫描。

## 10. 复审状态

- 第一轮 B-0/B-6：**关闭**（干预带可达、实验 mode 与节点激活已写死）。
- 第一轮 B-1–B-5：**R2-1–R2-7 覆盖，待复审确认**。
- 设计当前为 v3；需独立复审给出 PASS 后才进入实现。若复审仍 REVISE，只处理新增阻断项，不再扩大设计范围。

---

# 第三轮独立评审（最终版，data-validation 修订后）

## 11. 评审对象、范围与结论

- 评审对象：`docs/SIM8_DESIGN.md`，939 行，sha256 `e5523683537c42248dd30233168337ab2c38b868dfc0614e92445f7169be54e4`（2026-12-09 读取；本轮只读，未改设计/代码/配置/数据）。
- 相对 `4531d0b1` 的增量：`0.60 m/s` + `3/4` 帧、`severe_disagree=2.5 m/s`、`sigma_floor_m=0.10`（19.3 Hz）、A3/A4/A5/A6 数据修订、`stst` 语义、`v_trust` 不改基线选源，以及统计口径由 `2.25σ/3.7σ`、`1.9σ/2.4σ` 改为 `2.5σ/4.1σ`、`4.2σ/6.9σ`。本轮只复核这些增量与仍开放的阻断项，不重开已通过的第二轮非阻断项。
- 结论：**REVISE**，不 REJECT。核心架构（P1–P6、三路运动归因、有界逐帧修正、不可辨识即 AMBIGUOUS）仍成立；新阈值与统计量本身算术正确，`0.60/3/4` 在 10 Hz 下可在 0.8 s 内检出 +1 m/s。但最终文件仍有 3 个阻断项，其中 2 个为前轮遗留、1 个由 `sigma_floor` 与 4σ 运动门的新组合引入。

## 12. 第三轮阻断项

| 编号 | 位置 | 问题 | 为什么阻断 | 最小修复 | 验证 |
|---|---|---|---|---|---|
| B3-1 | §4.6 第 250–259 行；§8.2 第 523 行；§4.7 第 271 行 | `u` 沿 `d_P` 取符号，`r_long = r_xy·u`；而 §4.2 定义 `r = z − pred`，§4.5 的归因又用 `cos∠(r_xy,−d_P)`，§4.7 明说 `r≈−0.5 m`。因此 `r_long` 为负，β 公式的成立条件 `0<c_max<r_long` 永不成立，β 被钳到 0 | 主案例 +1 m/s 的 C2 先验膨胀永远不会发生；§4.7 的“第 1 帧修正 ≤0.30 m、2 帧拉回”无法由该公式实现。这是符号错误，不是参数问题 | 将公式中的 `r_long` 改为残差在修正轴上的**幅值**：`r_long_abs=|r_xy·u|`（或 `−r_xy·u`），条件改为 `r_long_abs>c_max`；若改为沿修正方向 `u_corr=−sign(d_P·u_body)u_body`，则膨胀项与公式必须同时改用 `u_corr`。并加单元测试：+1 m/s、`d_P≈0.5 m` 时 β>0 且 `Δp_C2` 指向 `−d_P` | +1 m/s 回放断言 `beta>0`、`Δp_C2·d_P<0`、首帧 `|Δp_C2|≤c_max`；与 §4.7 数值一致 |
| B3-2 | §4.3 第 162–169 行；§6.2 第 368–375 行；§2.3 第 73/75 行 | 19.3 Hz 实车取 `sigma_floor_m=0.10` 后，4σ 运动门为 0.40 m；而允许的最大区间 `dt≤0.35 s`，+1 m/s 偏差在该区间内最多只产生 0.35 m 的 NDT-速度残差。故 `motion_ok(e_L^Kistler)` 与 `motion_ok(e_L^Wheel)` 同时为真，§6.2 判为“NDT 匹配两者”→ AMBIGUOUS，V1 不抑制、C2 不进入 | 设计明说“运动证据用于确认方向与源归因”，但在 19.3 Hz 实车下，该门对 canonical +1 m/s **没有分辨力**；这正是 A6 新增 floor 后产生的交互。10 Hz 仿真无 floor 时 4σ≈0.24–0.26 m，0.3 s 才勉强可分，因此 §2.3 的“0.25–0.3 s”也不能外推到 19.3 Hz | 源归因不要用单区间 4σ 二值门：改用 0.5 s 累积残差（+1 m/s 对应 0.5 m > 0.40 m），或对 `e_L^Kistler`/`e_L^Wheel` 做相对比较（argmin + 分离裕度），或给归因单独设更小的 `k_motion`/阈值。明确 19.3 Hz 的 +1 m/s 由速度窗口检测、由累积运动/相对残差归因；补一个 19.3 Hz 回放或合成用例 | 19.3 Hz、+1 m/s、dt≤0.35 s 下断言 `trust_source=Wheel`、`ρ_P=SUSPECT`、至少一次进入 V1/C2；同时正常段 `motion_ok` 误判率不升高 |
| B3-3 | §9.2.1 第 602–603 行；§5.4 第 348 行；§12.3 第 727 行、统一配置第 755 行 | `diagnostics_only=true` 只在 `enable=true` 时生效；而 `enable=true` + `LegacyFixed` 明确抛 `SIM8_REQUIRES_MANAGED_LIDAR_MODE`；但 §9.2.1 与 §12.3 又要求 E0/E1 在 Legacy 和 `calibrated_fixed` 关闭态各跑一遍。E1 的 Legacy 臂无法按该配置启动 | E1 是“诊断零动作”的入口实验；Legacy 臂要么抛错、要么把 `diagnostics_only` 置为无意义（`enable=false`），两种都不验证诊断路径。这是配置语义自相矛盾，不是实现细节 | 改为“E0 在 Legacy 与 `calibrated_fixed` 关闭态各跑；E1 只在 `calibrated_fixed` 诊断态（`enable=true, diagnostics_only=true`）跑”；若确需 Legacy 诊断，显式加“`diagnostics_only` 例外：Legacy 下只记录、不注册 C1/C2/V1、不派发 shadow”，并单列其验收 | 启动配置表与 manifest 能实际启动 E1；Legacy E0 仍逐位不变；E1 的 0 action 与指标差可复算 |

## 13. 第三轮非阻断项

1. **N3-1（V1 正常误抑制的验收口径）**：§2.4 第 86 行已正确承认 0.60 m/s 在 SIM-1 正常窗口约 1% 越限，并要求“正常误抑制率列入 E1 实测”；但 E1 的通过判据（第 727 行）仍只有“0 次 action；指标差 ≤0.002 m/0.002°”，没有给出误抑制率的数值门。`diagnostics_only` 只记录不动作，能记录“would-be suppression”，但不能验证真实抑制；E7 的“0 误动作”才是实际门。建议在 E1 增加 `would-be V1 suppression rate` 指标（10 Hz 与 19.3 Hz 分列，阈值由 E7 或 0.1% 量级给出），并在 B3 正常段实测；否则“1% 越限”只是被承认，没有被验收。
2. **N3-2（A3 的 5× 只覆盖位置）**：§7.2 第 425 行与 §14.1 第 853 行的“低估约 5×”对应位置方差（真实 P50 1.20 m² vs 固定 0.25 m²）；yaw 真实 P50 0.60 rad² 对固定 `(1°)²≈3.0e−4 rad²` 约为 2000×。由于实车已明确**不替换**、直接使用消息 R，这不是功能阻断；建议把风险行写成“位置约 5×、yaw 约 2×10³×”，避免读者误以为替换只差 5 倍。
3. **N3-3（`stst` 的表述）**：第 362 行已正确说明 `stst` 是运动/静止位而非健康位；但第 358 行输入表仍把 `stst==0` 放在“有效性”列。建议改名为“现有运动门”或加注“不是健康判据”，防止后续实现把 `stst=0` 当传感器健康证据。该语义已由 T7 数据核实，不影响本轮机制。
4. **N3-4（0.25–0.3 s 的适用范围）**：§2.3 第 73 行的“+1 m/s 在 0.25–0.3 s 被运动证据稳定检出”只在 10 Hz、无 floor 的短/中区间成立（中区间 4σ≈0.262 m，0.25 s 时 0.25 m 仍略低，0.3 s 才过门）；19.3 Hz 加 floor 后如 B3-2 所述不可用。建议明确写成“10 Hz 仿真；19.3 Hz 用速度窗口/累积残差”，以免与 A6 的 floor 冲突。

## 14. 本轮已核对的通过项

- `0.60 m/s` 的统计：SIM-1 窗口均值 std 0.239 → 2.5σ，Loop8 0.145 → 4.1σ；+1 m/s → 4.2σ/6.9σ，算术正确。`3/4` 帧持续与 `0.6–0.8 s` 窗口填充延迟在 10 Hz 下自洽；0.5 s 故障允许“基线安全”，1/2 s 故障从异常结束计恢复 ≤0.8 s，与 §13.1 的“从异常结束计”一致。
- `severe_disagree_mps=2.5`：低于 +3 m/s 边界，E3c 的 +3 m/s 必然进入 `SEVERE_DISAGREEMENT`，0 次 C2；20 s 质量拒绝不再承诺 ≤5 m，改为报告基线漂移，与 SIM-7 A20 的 6.45 m 一致。
- A3：Loop8 `/localization/ndt_pose` 协方差为真实值（x P50 1.20 m²、P99 3.19；yaw P50 0.60 rad²；哨兵 0%），实车禁用 `SubstituteCalibratedR`、使用实际 R 的结论正确；`5×` 仅适用于位置（见 N3-2）。
- A4：manager 使用绝对 4/10 fitness 阈值；正常 SIM-1 0 触发；相对 z 的 44/31 帧不作为质量门，§7.4 的“诊断/旁路而非新增相对门”与数据一致。
- A5/E6：Loop7 `twist_from_ins` 全零但 Kistler 输入非零（vx mean 1.06、min 0.22），E6 只能作为合成类比，不能声称复现真实故障；设计已如此表述。
- `stst`：Loop7 行驶段全 0、停放段以 1 为主，V1 不把它当故障证据；与验证表一致。
- `v_trust` 不改变基线融合源选择：§6.2 第 375 行明确；AGREE 时仍按现有规则融合 Kistler 并抑制 Wheel，避免监督器参考污染基线。
- R2-1–R2-7 的文本处置仍成立：shadow raw tap、`d_P_rem`、C1c 双触发、base-R NIS、`corr_total`、E3c、fitness backend 均已在最终文件保留；本轮未发现这些改动被回退。

## 15. 开放数据问题与复审清单

**开放数据问题**

- Q3-1：0.60 m/s 正常窗口越限约 1% 在加上“NDT 方向一致 + Wheel 交叉”后，实际 V1 误抑制率是多少？需在 SIM-1 10 Hz 与 Loop8 19.3 Hz 正常段分别统计 would-be suppression；这是 E7 能否做到 0 误动作的关键。
- Q3-2：19.3 Hz 的 +1 m/s 归一化残差 0.35 m < 4σ=0.40 m；用 0.5 s 累积残差（0.5 m）或相对残差能否稳定归因？需回放/合成验证，尤其无 GT 的 Loop8 只能报告一致性。
- Q3-3：A3 的 yaw 协方差真实值约 0.60 rad²，若未来有人误用 `SubstituteCalibratedR`，固定 `(1°)²` 会低估约 2000×；当前实车路径已禁用替换，但需在实现检查中禁止该组合。

**复审清单**

- [ ] B3-1：`r_long` 改为幅值/反向投影，β>0 条件与 `P+βuu^T` 方向一致；+1 m/s 单测断言 β>0 且 `Δp_C2` 反向于 `d_P`。
- [ ] B3-2：19.3 Hz 源归因不再依赖单区间 4σ；给出累积/相对判据与 +1 m/s 19.3 Hz 用例；明确 §2.3 的 0.25–0.3 s 仅适用于 10 Hz。
- [ ] B3-3：E0/E1 的 mode 配置改为可实际启动；E1 不再要求在 Legacy 下同时 `enable=true` 与 `diagnostics_only=true`。
- [ ] N3-1：E1 增加 would-be V1 误抑制率指标与阈值，或明确由 E7 0 误动作承担该验收。
- [ ] N3-2：A3 风险行区分位置 5× 与 yaw ~2000×；实现中禁止实车 `SubstituteCalibratedR`。
- [ ] N3-3：`stst` 输入表改名/加注为运动门，不作为健康判据。
- [ ] N3-4：0.25–0.3 s 运动检出表述限定 10 Hz；19.3 Hz 用速度窗口/累积残差。

本轮未修改 `docs/SIM8_DESIGN.md`、任何源码、配置或数据；仅在本文件追加第三轮记录。若上述 3 项阻断修复后，且 E1/E7 的误抑制实测可接受，方可进入 PASS 复审。

---

# 第四轮复核（新会话，单次）

## 16. 第四轮复核（新会话，单次）

- 评审对象：`docs/SIM8_DESIGN.md`，971 行，sha256 `eb447fd3568685a79e54bd922d35ae0a577a51817389d06c55ed81fb5d846f5b`（2026-12-09 读取，与本轮预期哈希一致；本轮只读，未改设计/代码/配置/数据）。
- 逐字阅读的代码：`include/eskf_localizer/manager/lidar_observation_manager.hpp`、`src/manager/lidar_observation_manager.cpp`、`src/delayed_replay.cpp`、`include/eskf_localizer/delayed_replay.hpp`、`include/eskf_localizer/measurements/optical_velocity.hpp`、`include/eskf_localizer/measurements/wheel_velocity.hpp`、`src/state_estimator.cpp`、`include/eskf_localizer/manager/velocity_input_manager.hpp`、`src/manager/velocity_input_manager.cpp`、`include/eskf_localizer/kalman_filter/eskf_filter.hpp`、`src/eskf_node.cpp`（第 1–1430 行）、`config/eskf_localizer.yaml`、`research/sim1/eskf_sim.yaml`。
- 第三轮 B3-1/B3-2/B3-3 的阻断修复均已核对为本版真实存在，且除 B3-2 的 C2 入口外均内部自洽；本轮另发现两个第三轮未覆盖的阻断问题（B4-1 锚点/幅度门、B4-2 fallback 纯 IMU 不可达）。

### 16.1 复核查验表

| 项 | 结论 | 一行证据与位置 |
|---|---|---|
| B3-1：`r_long_abs` 幅值/符号/维度/有限性 | PASS | §4.6（L256–277）`r_long_abs=|r_xy·u|`、`u=sign(d_P·u_body)·u_body`、`β=c_max·r_u/(r_long_abs−c_max)−p_u` 量纲一致（全 m²）；一轴修正幅度 =c_max 的一阶推导与此公式逐项吻合；`r_long_abs→c_max+` 时 β 由 `clamp(…,0,4.0)` 封顶，不出现 NaN/发散；符号自检 `Δp_C2·d_P_init<0`（L272）与 `r≈−d_P`（§4.7 L284）一致；跨耦合由 §8.2 L549 更新后检查/回滚兜底 |
| B3-2：0.5 s 端点窗口 + `match()` 0.10 m 边距，19.3 Hz V1 | PASS（V1） | §4.3（L173–183）端点法 `e_long^K≈0.5>0.40`、`e_long^W≈0.11<0.40`、`0.11+0.10≤0.5` → 唯一 `match(Wheel)`；速度窗 `|μ_x|=1.0>0.60`（§4.4）→ V1 抑制可达；19.3 Hz 与 10 Hz 语句分列正确（§2.3 L73） |
| B3-2：+1 m/s 在 19.3 Hz 触发 C2 入口 | FAIL | 见 B4-1：C2 入口的 P5 幅度门与锚点冻结时点矛盾，canonical +1 m/s 无法通过 `|‖r_xy‖−‖d_P_init‖|≤0.50 m` |
| B3-3：E0/E1 可启动配置与激活 | PASS | §9.2.1（L620–629）+§12.3（L754–755）：E0 `enable=false` 在 Legacy 与 `calibrated_fixed` 各跑一遍（不触发 `enable+Legacy` 抛错）；E1 仅 `calibrated_fixed` 诊断态；`enable+Legacy` 在 `eskf_node.cpp` 参数解析处抛 `SIM8_REQUIRES_MANAGED_LIDAR_MODE`（与现有 `std::invalid_argument` 风格一致，L225/L273）；实测 `config/eskf_localizer.yaml:13`=`legacy_fixed`、`research/sim1/eskf_sim.yaml:13`=`calibrated_fixed`，三者互洽 |
| N3-1：E1 would-be V1 误伤率 ≤0.1% | PASS | §12.3 E1 + §13.1「正常观测误伤率（含 V1 误抑制）≤0.1%，10/19.3 Hz 分列」，E7 0 误动作并行兜底 |
| N3-2：sentinel 位置 5×/yaw ~2×10³×，禁实车替换 | PASS | §7.2（L449）区分 `1.20/0.25≈5×` 与 `0.60/3.0e−4≈2×10³×`；§14.1「实车禁用替换」、`sentinel_substitute` 默认 false |
| N3-3：`stst` 措辞 | PASS | §6.1（L371–375）明确「运动/静止状态位，不是健康位」，V1 不作为故障判据 |
| N3-4：检测时长只限 10 Hz | PASS | §2.3（L73）「0.25–0.3 s 仅 10 Hz」；19.3 Hz 用速度窗/端点窗口；§13.2 阈值表一致 |
| 5：总体数学一致性（σ 表/d_P/c_max/状态机/§13 常量） | FAIL | B4-1（锚点 vs 幅度门）；其余 §2.3 σ 表、§4.6 c_max、§5 状态机、§8 触发、§13 常量逐项一致 |
| 6：实现可行性对照真实代码 | PASS（含非阻断） | §9.2 插入点与 `evaluate()/update()` 真实签名吻合（见 16.3 N4-2/N4-3）；`Snapshot` 加 `sim8_state`、shadow tap、veto 在结构上可行 |
| 7：可辨识性边界诚实 | PASS | §1.2/§2.6 P1–P6/§8.4/§14.2 明确绝对偏移不可辨识、必须 AMBIGUOUS；fitness/NIS 不作源归因（§2.5、§5.1） |

### 16.2 新阻断项（第三轮未覆盖）

**B4-1　`d_P_init` 锚点冻结在「检测时点」而非「故障起点」，P5 幅度门在 canonical +1 m/s 下不可通过**

- 位置：§4.5 L218（锚点冻结）、L248（`|‖r_xy‖−‖d_P_init‖|≤0.50 m`）；§4.7 L284（`d_P≈0.5 m，r≈−0.5 m，幅度一致`）；§2.4 L86（识别延迟 0.6–0.8 s）。
- 事实：`t_0` 取「ρ_P 首次变为 SUSPECT 之前的最后一帧」。而 ρ_P=SUSPECT 的唯一速度故障分支（§5.1）依赖速度窗 `|μ_x|>0.60` 且 3/4 帧持续，§2.4 明确该窗需 0.5 s 填充 + 持续，检测延迟约 0.6–0.8 s。在此延迟内 ρ_P=GOOD，§4.5 又规定「否则每帧重新锚定」，故 `d_P_init` 在检测时点 ≈ 单帧增量（19.3 Hz ≈0.05 m、10 Hz ≈0.1 m），**不含**检测前已累积的漂移。随后 `d_P_init` 以 1 m/s 从 0 增长，而 `r_xy` 反映「故障起点以来的全量漂移 D(t_0) + 检测后增量」。当 `d_P_init` 跨过 0.40 m 干预带下界时，`‖r_xy‖−‖d_P_init‖ ≈ D(t_0)`（恒定）。P5 入口幅度门要求 `≤0.50 m`，即要求 `D(t_0)≤0.50 m`、也就是检测延迟 ≤0.5 s，与 §2.4 的 0.6–0.8 s 直接矛盾。
- 后果：§4.7 的数值例默认 `d_P_init ≈ 全量漂移 ≈ r_xy`（隐含锚点在故障起点），而 §4.5 的锚点语义给出 `d_P_init≈0`；二者在同一文件内互斥。按 §4.5 实现，canonical +1 m/s 的 C2 入口幅度门不通过，E3a「1/2 s 恢复」必然失败（或实现者被迫放宽幅度门，破坏「有界、可归因」承诺）。这是机制级矛盾，不是调参。
- 最小修复（择一，并同步改 §4.7）：
  1. 把 `d_P_init` 的锚点回拨到「速度分歧窗口起点」（`t_k−0.5 s`），因为监督器本就保留 0.5 s 速度环形缓冲（§9.1 State 64 项），可对 Kistler/Wheel 两路各自回溯积分 0.5 s 位移，使 `d_P_init≈全量漂移≈r_xy`；需在正文写明「故障确认后回拨锚点到分歧窗口起点」并定义窗口起点判定规则。
  2. 或把幅度容差 `magnitude_tol_m` 放宽到 ≥ 检测延迟对应的漂移（≥0.8 m），并相应把 `min_dp_m` 与幅度门统一，明确承认「入口幅度一致性以检测延迟为下界」。
  3. 或明确定义「故障起点」的在线回溯判定（如首个使 `|μ_x|` 超过正常带的窗口首帧），并说明其不确定度如何被幅度门吸收。
- 验证：固定回放 +1 m/s，逐帧记录 `d_p_init`、`r_xy`、`ρ_P` 首次 SUSPECT 时点；断言检测时点的 `D(t_0)` 与 `d_p_init` 关系符合所选锚点语义；断言 E3a 每个 1/2 s 子例确实进入 Recovering（否则该子例计入失败，不得以「基线安全」回避）。

**B4-2　`fallback=false` 的「抑制期为纯 IMU 预测」按现机制不可达（wheel 在 100 ms 后仍被融合）**

- 位置：§6.3 L411（抑制作用层只 skip `veto_source`）、L415–422（fallback 语义）；代码：`src/state_estimator.cpp` L350–353（`kistler_x_fused` 依赖 `fusion_.velocity_stamp_ns`）、L357–361（`wheel_suppressed_by_kistler` 早退）。
- 事实：OPTICAL_FAULT 下 `veto_source=Kistler`，§6.3 的作用层只在 `step()` 的 Optical/Wheel 分支 skip「该源」，wheel 分支不被 skip。wheel 是否被提交取决于 `processWheel` 的 `kistler_x_fused = fusion_.have_velocity && !velocity_from_wheel && |wheel−velocity_stamp|≤100 ms`。veto 开始后 Kistler 不再融合，`fusion_.velocity_stamp_ns` 停在上一次融合的 Kistler 时刻，约 100 ms 后变陈旧 → `kistler_x_fused=false` → `ingestWheel` 不再抑制 → wheel 提交并融合。即 `fallback=false` 只在抑制头 100 ms 是纯 IMU，其后 400 ms（0.5 s 抑制窗内）wheel 实际被融合，与 §6.3「抑制期为纯 IMU 预测」、§8.2「纯 IMU 预测，状态明确标注」矛盾；B3 的 fallback off/on 两臂因此混同。
- 后果：不是措辞问题。设计自己强调「两条回退路径分别验证，不得把纯预测表述成 Wheel 参考」（§6.3 L422），但机制只 skip 故障源、未 skip 对侧源，无法产出「纯 IMU」这一臂；实现者只能二选一（静默融合 wheel 违背设计，或额外暗增 wheel veto 偏离设计）。
- 最小修复：在 §6.3 明确「`fallback=false` 时，抑制期内对 `veto_source` 与对侧速度源（wheel）同时 veto，只保留 IMU 传播；`fallback=true` 时才以 `setOpticalVeto(true)` 放行 wheel」；或等价地在监督器 veto 状态里令 `kistler_x_fused` 保持为真直到释放，并在 Snapshot 中记录该覆盖。同时把 §8.2 第 1 条对 OPTICAL_FAULT 的「纯 IMU 预测」与该规则对齐。
- 验证：gtest 在 OPTICAL_FAULT + `fallback=false` 下断言 0.5 s 抑制窗内 Wheel 融合事件数为 0；`fallback=true` 下断言 wheel 在 veto 后按事件重放被融合；两臂分别报告，不得混同。

### 16.3 非阻断项

1. **N4-1（shadow 事件的去重与派发时点）**：`DelayedReplay::ingest` 的 `DUPLICATE_HEADER_STAMP` 判定（`src/delayed_replay.cpp` L384–393）只比对 `use_x/use_y`，不比对 `supervisor_only`；同一 `(stamp, use_x, use_y)` 的 shadow 事件会被当成重复丢弃。`processWheel` 在 `wheel_suppressed_by_kistler` 时早退（`state_estimator.cpp` L357–361），shadow 派发必须插在该早退**之前**才能捕获被抑制的 wheel。两处均为可实现的小改动，但 §6.3/§9.3 应写清去重键含 `supervisor_only` 与插入点位置。
2. **N4-2（`sim7_quality_reject` 移入 `evaluate()` 与其「const、无副作用」冲突）**：§10 表与 §9.2 注释称把 `sim7_quality_reject` 移到 `evaluate`，但注入的相对时间基准 `first_lidar_stamp_ns` 是 `State` 字段（`lidar_observation_manager.cpp` L147–157 在 `update()` 内先写再注入），`evaluate()` 是 const 且无 State 入参。建议保留在 `update()` 内、由 preview 一致性处理，或给 `evaluate()` 显式传入相对时间基准。注入默认关闭，非阻断。
3. **N4-3（`base_nis` 与 monitor 的逐通道统计是两回事）**：§7.3 旁路条件用标量 `base_nis≤6.0`，而 monitor 触发是逐通道归一化 z 统计（`lidar_observation_manager.cpp` L204–243），两者并非同一量。设计已明确新增 `out.base_nis` 并在 monitor 前计算，语义自洽；但「base-NIS 小 ⇔ 该帧健康」在有单通道阶跃时可不同，§7.3 已用 `motion_ok` 2/3 + 质量非 Suspect 兜底，故非阻断，仅提示实现时保留逐通道复核。
4. **N4-4（`evaluate` 预览与 `update` 内部二次 `linearize`）**：§9.2 预览用 `lidar_.linearize` 计算 `base_nis`，`update()` 内部仍会再 `linearize` 一次（L167）；二者确定且廉价，非阻断，但 E0 的 0 容差比较应以 `update` 内部那次为准。

### 16.4 结论

**REVISE。** 第三轮 B3-1/B3-2/B3-3 与 N3-1–N3-4 的修复均真实存在且除 B3-2 的 C2 入口外自洽；但本版仍有 2 个机制级阻断，必须修复后复审，不扩大范围：

- **B4-1**：`d_P_init` 锚点冻结在检测时点，与 P5 幅度门 `|‖r_xy‖−‖d_P_init‖|≤0.50 m` 及 §4.7 数值例矛盾；canonical +1 m/s 无法进入 C2。
- **B4-2**：`fallback=false` 的「纯 IMU 预测」按现机制不可达，抑制窗内 wheel 在 100 ms 后仍被融合，B3 两臂混同。

非阻断：N4-1（shadow 去重键/派发时点）、N4-2（`sim7_quality_reject` 与 `evaluate` const 冲突）、N4-3（`base_nis` 与逐通道统计语义）、N4-4（预览/update 二次 linearize）。本轮未修改 `docs/SIM8_DESIGN.md`、任何源码、配置或数据。

---

# 第五轮复核（v4，仅复评第四轮 B4-1/B4-2 与 N4-1–N4-4）

## 17. 第五轮复核（v4，仅复评第四轮 B4-1/B4-2 与 N4-1–N4-4）

- 评审对象：`docs/SIM8_DESIGN.md` v4，991 行，sha256 `22e8ed6d8f1e8117cd2bd155443ef131e6c5e35d1746f30f234520de9057727b`（2026-12-09 读取，与协调方最终哈希一致；本轮只读，未改设计/代码/配置/数据）。
- 范围：只复评第四轮 B4-1、B4-2 与 N4-1–N4-4 的修复是否真实、是否引入新矛盾，不扩大到新范围。复用的代码事实沿用 §16 已核对的 `delayed_replay.cpp`/`state_estimator.cpp`/`velocity_input_manager.cpp`/`lidar_observation_manager.cpp`/`eskf_filter.hpp`/`eskf_node.cpp` 阅读结论。

### 17.1 复评清单

| 项 | 结论 | 证据与位置 |
|---|---|---|
| B4-1：`d_P_window` 固定 0.5 s 回溯与 P5 幅度门自洽（canonical +1 m/s 可进 C2） | PASS | §4.5 L210–221：`t_ref=最近 stamp≤t_k−0.5 s`、`d_P_window=Δp_E^W−Δp_trust^W`，与 `r_xy=z−pred` 同时间基；0.5 s 回看恒定捕获 0.5 s×1 m/s≈0.5 m 漂移（含检测延迟内漂移），`r≈−0.7`、幅度差 0.2≤0.50（§4.7 L295）。入口冻结改为「首次同时满足 Watching→Recovering 全部守卫的那一帧才取 `d_P_init=d_P_window` 并冻结，未满足不冻结、下帧重算」（L221），规避了在干预带下界之下锁定过小值的问题；§5.3 L359、§8.2 L560 与之一致 |
| B4-2：`fallback=false` 纯 IMU 臂机制可达 | PASS | §6.3 L423/L427：`veto_source=Kistler ∧ fallback=false` 时 `step` 的 Wheel 分支按 `SIM8_SUPPRESSED_WHEEL` 跳过（同时 veto 两源），并写明 `kistler_x_fused` 100 ms 陈旧导致原机制不可达；§8.2 L560 置 `suppress_wheel=true`；§12.4 L813 断言抑制窗内 Wheel `fused=true` 事件数为 0、`fallback=true` 时 ≥1。对照代码 `state_estimator.cpp` L350–353（`kistler_x_fused` 依赖 `fusion_.velocity_stamp_ns`）与 `delayed_replay.cpp` L217（Wheel 分支可 gate），机制成立 |
| N4-1：shadow 去重键含 `supervisor_only` 且派发早于 `processWheel` 早退 | PASS | §6.3 L419（派发时点：插在 `wheel_suppressed_by_kistler` 早退之前）、L420（`ingest` 身份键 `(source,stamp,supervisor_only)`，监督器窗口按 `(source,stamp)` 去重）；§10 L675（`delayed_replay.cpp` 去重键含 `supervisor_only`）。对照 `delayed_replay.cpp` L384–393 的 `DUPLICATE_HEADER_STAMP` 判定与 `state_estimator.cpp` L357–361 的早退，插入点与键均明确 |
| N4-2：`sim7_quality_reject` 留在 `update` 并与 sim8 互斥 | PASS | §10 L676（`sim7_quality_reject` 仍留在 `update`，依赖 `State::first_lidar_stamp_ns`，`evaluate` const 无 State；且 `sim8.enable=true` 时禁止同开）；§9.2 L610 注释「sim7 注入仍在 update 内」；§12.3 统一配置仍「`sim7_quality_reject` 仅质量拒绝实验开启」。与代码 `lidar_observation_manager.cpp` L149–157 一致 |
| N4-3：`base_nis` 为标量整体判据、与逐通道 monitor 独立 | PASS | §7.3 L468（`base_nis` 是 6 维一致性的标量整体判据，与 monitor 逐通道 z 统计不是同一量；旁路以 `motion_ok` 2/3 与质量非 Suspect 兜底）。与 `lidar_observation_manager.cpp` L204–243 的逐通道归一化统计语义一致 |
| N4-4：E0 以 `update()` 内部线性化为准 | PASS | §12.4 L814（0 容差比较以 `update()` 内部 `linearize`/Joseph 为准，预览侧 `linearize` 不参与 Estimate）。与 §16 N4-4 一致 |
| 是否引入新内部矛盾（位姿环 hold 语义 / 去重 / Snapshot 大小） | PASS（附非阻断说明） | §9.1 L602（位姿环 32 项，accepted/`SIM8_FORCED` 写更新后、hold 写传播后位置）、§7.5 L514（hold 写传播后位置供 `t_ref`）、§9.3 L650（shadow 不写位姿环）三者互洽；Snapshot 从 <8 KB 更新为 <10 KB（§9.3 L647），速度窗「每源 64 项」与 §9.1 一致；见 17.2 三条非阻断澄清 |

### 17.2 非阻断澄清（不扩大范围，实现时落实即可）

1. **「窗口内分类发生变化→AMBIGUOUS」措辞易误读**（§4.5 L219）：canonical +1 m/s 的仲裁在检测时点必然由 AGREE 变 OPTICAL_FAULT，若把「分类」按字面理解为「仲裁态」，则该句会误判 canonical 为 AMBIGUOUS，与 §4.7/E3a 相矛盾。建议改为「窗口内 `v_trust` 源发生变化（如 OPTICAL_FAULT↔WHEEL_FAULT）→ AMBIGUOUS」，明确 AGREE→OPTICAL_FAULT 的检测转变不在其列（§4.7 已隐含此意）。
2. **`p_E(t_k)` 的「处理后」基准与 `r_xy=z−pred` 的先验基准需对齐**（§4.5 L214）：入口帧 `d_P_window` 在 `onLidarPreview`（更新前）计算，此时当前帧只有先验位置；若按字面取「处理后」后验，会与 `r_xy`（对先验取残差）错位。位姿环存过去帧后验、当前帧取先验，才是与 P5 幅度一致性匹配的实现；建议正文点明「入口帧 `p_E(t_k)` 取更新前先验位置」。
3. **10 Hz 下幅度门较紧**（§4.5 L259、§2.4 L86）：`d_P_window` 被 0.5 s 回看封顶在 ≈0.5 m，而 `r_xy` 随检测延迟（0.6–0.8 s）+2/3 持续（10 Hz≈0.3 s）增长，入口时 `‖r_xy‖` 约 0.9–1.1 m，`|‖r_xy‖−‖d_P_window‖|` 逼近 0.50 m 门；19.3 Hz 因 2/3 持续仅 ≈0.16 s 更宽裕。此为数据相关的紧量，非逻辑矛盾，§12.4 L812 的入口幅度断言是正确守卫；若 10 Hz 实测越界，需回看 2/3 持续或回看窗长度，属下一轮范围。

### 17.3 结论

**PASS。** 第四轮 B4-1、B4-2 与 N4-1–N4-4 的修复均已真实落地且内部自洽：B4-1 以固定 0.5 s 回溯窗口 `d_P_window` 统一了 `r_xy` 的时间基并包含检测延迟内漂移，入口冻结改为「守卫首次全通过才冻结」，canonical +1 m/s 在机制上可进入 C2；B4-2 以 `suppress_wheel` 同时 veto 两源，纯 IMU 臂在 `step()` 的 Wheel 分支可达；N4-1–N4-4 均写入正文并有对应断言。未发现新的阻断性内部矛盾。17.2 三条为非阻断澄清，可在实现时随注释落实，不改设计语义。本轮未修改 `docs/SIM8_DESIGN.md`、任何源码、配置或数据。

## 18. 主 Agent 处理记录（评审闭环）

- 评审哈希：`22e8ed6d8f1e8117cd2bd155443ef131e6c5e35d1746f30f234520de9057727b`（§17 结论 PASS）。
- 已按 §17.2 的非阻断澄清把两点写入设计（不改语义）：§4.5 明确“窗口内 `v_trust` 来源翻转才 AMBIGUOUS、同分类数值过渡不受限”，以及入口帧 `p_E(t_k)` 取更新前先验（与 `r_xy=z−pred` 同一时间基）。第三点（10 Hz 幅度门较紧）保持原设计，由 §12.4 E3a 入口幅度断言作为实验守卫；若实测越界，按评审建议回看 2/3 持续或回看窗长度，属下一轮范围。
- 澄清后最终设计哈希：`38e89d58d821373f7a51f76a1293e562ace14995739e51f0dc06dcbc6b093e32`（991 行）。
- 结论：评审闭环完成，进入实现（§15.2 顺序，从 C0 开始）。

---

# 第六轮复核（实现后设计增补，仅评 delta）

## 19. 实现后增补复核（匹配规则、256 项速度环、快照尺寸）

- 评审对象：已评审 v4 基线 `38e89d58d821373f7a51f76a1293e562ace14995739e51f0dc06dcbc6b093e32`（991 行）与其工作树增补的 delta。评审时 delta 稿哈希为 `22ef86b2a7750da2505ed6806e359d49aa92469949373aae82047a64e0d6549e`（988 行）；评审由独立只读代理执行（高等级思考），仅核对 delta 与代码、测试、E5/Loop8 证据，未修改任何文件。
- delta 内容：§4.5 唯一匹配改为“本方窗口 ok 且对方窗口 fail”，两源均在 0.40 m 容差内时不再归因；§9.1 速度环 64→256 项；§9.3/§11 实测 `State=15 208 B`、Snapshot≈17.3 KB，目标由 <10 KB 放宽到 <20 KB。
- 评审核对结论：
  - 代码与规则一致（`src/sim8_credibility_supervisor.cpp` 中 `match_kistler = k_ok && !w_ok`、`match_wheel = w_ok && !k_ok`），both-ok/both-fail 均不匹配，单源路径不归因；E6e 的 `|e_K|>0.40`、Wheel ok 仍唯一 `match(Wheel)`。
  - 测试同时区分新旧规则与 64/256 项：`BothInToleranceDoesNotAttributeFault` 在旧 0.10 m 顺序余量下会误判 `OPTICAL_FAULT`；`KistlerFaultClassifiedOpticalFaultAt250Hz` 在 64 项下窗口只覆盖 0.256 s、`k_ok/w_ok` 均失败而无法得到 `k≈−0.5`。
  - `integrateRing` 的 256 项指针缓冲与端点插值正确；256 项在 500 Hz 下覆盖 0.512 s、250 Hz 下 1.024 s，满足当前实车 250 Hz；硬上限约 512 Hz，超过后静默截断，属记录边界。
  - 尺寸估算与实测 15 208 B 一致；Snapshot≈17.3 KB < 20 KB，`State` 仍 trivially copyable、无堆。
  - 证据：`L8K_sim8_r2` 的 14 个 OpticalFault 帧均 `match_wheel=1`、`match_kistler=0`，`k∈[−0.61,−0.41]`、`w∈[−0.07,0.07]`；`L8_sim8_r2` 为 1080 Agree + 1 None、0 故障归因；`N_sim8b` 0 抑制、RMSE 0.339。
- 非阻断项与处理：
  - N-1 `window_long_fail` 未定义：已在 §4.5 写明 `window_long_fail ≜ ¬window_long_ok`，UNKNOWN 按 fail 处理。
  - N-2 头文件 `onOptical` 注释仍写 “64-entry”：已改为 256-entry（仅注释，行为不变）。
  - N-3 E5 证据未直接归档：已改为引用可核查的归档结果——`N_sim8` 在相对 42.8 s 出现错误 `OPTICAL_FAULT`，Kistler 融合缺口 1.22 s，Seed P99/最大误差 1.058/1.215 m（基线 0.504/0.515 m）；`N_sim8b` 无缺口且回到 0.504/0.515 m。删除未归档的 `|e_K|=0.29/|e_W|=0.10` 具体数值。
  - N-4 §12.3 E5 行未定义正常对照臂：已补“含无注入正常对照臂（N_base/N_sim8b）”。
- 处理后的最终设计哈希：`964625b5f487b3705d8e8edd2bca5a481cf8b2c343e80846ded6713f842500a1`（988 行）。N-1/N-2/N-4 为文字/注释修正，N-3 仅把证据改为归档可核查值；匹配规则、256 项环与尺寸声明未变，不触发重跑。
- 结论：**PASS**。增补与代码、测试及 E5/Loop8 证据一致，无阻断性矛盾。§17/§18 的历史结论与哈希保持不变；本 §19 只记录实现后 delta 的复核与处理。
