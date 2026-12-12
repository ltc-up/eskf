# Phase NM8: 原生重放资格与 Kistler 耦合（2026-12-12）

## 结果摘要

本轮确认了 `states.csv` 的时间语义错误，并量化了它在旧 NM7 重放器中的直接影响；Kistler 速度观测的当前右误差 Jacobian 通过了 15 维数值检查。**原生双控制臂 Gate 1 未通过/尚未运行**：当前没有包含所有管理器、延迟重放历史和事件截止状态的完整 fork。因而不把旧 NM7 的增益置零结果升级为合格因果实验，也不运行依赖 Gate 1 的 Kistler 消融、独立预测验证、固定 LiDAR 融合/中断或真实闭环。

## 资格与复现边界

NM8 预注册冻结五个 NM7 开发窗（49.1、85.8、118.6、145.3、197.7 s）、独立验证窗选择规则和 Gate 阈值，见外置卷 `phase_nm8_kistler_coupling_2026-12-12/plan.md`、`manifest.json`。原始数据和大体积产物保持外置；本地只提交小型复核脚本、数学测试和阶段报告。

`StateEstimator` 的完整实验状态不止 15D 名义状态/P/held IMU：它还持有 DelayedReplay 的 base checkpoint、事件/快照/decision/seen 集合、速度仲裁、IMU FIR 与源切换、初始化 IMU/速度缓存、传感器模式、状态机、融合缓存、待重试事件、event ID 和 revision bookkeeping。状态机及传感器模式管理器含互斥锁，现无完整 clone/fork 接口。NM7 导出的稀疏 checkpoint 未携带这些内容，不能作为原生同步控制臂。

SIM-1 同次运行的 `/localization/eskf/prediction` 有真实状态 Header，能够与 `states.csv` 行在同次 MCAP 中配对，无需用 GT 拟合时移。统计 3,126/3,126 行均找到同状态：`ros_now − state_stamp` 的 p50/p95/p99 为 3.905/3.945/4.038 ms，范围 −6.028 至 +12.389 ms，其中 3,028 行为正。状态位姿匹配残差 p50/p95/max 为 0.376/2.71/25.75 mm；CSV 流未设置往返双精度格式。85.8 s 例中 matched state Header 早于 trace 时间 3.938 ms，而两者位姿残差仅 0.394 mm、姿态差 0.000559°，确认这主要是时间标签与低精度序列化问题，不是对应另一个状态。

NM7 五个窗口的时间偏移分别为 +3.891、+3.938、+3.932、+3.907、−0.111 ms。按当时速度乘以绝对时间差得到 12.66、19.68、16.41、10.78、0.48 cm 的运动尺度。该值不是定位误差，但足以说明前四窗的时间标签与 8–15 cm 研究/归档差异同量级；197.7 s 则不能由该偏移解释。

对 85.8 s 的旧 NM7 runner 执行预注册单变量反事实：保持初始名义值、被截断的 P、held IMU、全部事件与顺序、二进制/动态库及参数不变，只把 `initial.csv.stamp_ns` 替换为同次运行匹配到的 prediction Header。10 s 末位置差为 IMU-only 11.899 cm、IMU+Kistler 12.214 cm、完整 LiDAR 分支 6.771 cm。该结果证明旧 runner 对 state Header 标签敏感，不能证明它是原始差异的唯一根因；也不能替代 Gate 1。未找到可用于“首个 native 分歧事件”的同次 N0/S0 记录，首个分歧仍 NOT_RUN。

## Kistler 模型数值核验

源码实际模型为

\[
h(x)=A\{R^T v+(\omega_{held}-b_g)\times l_k\},\quad r=z-h(x),
\]

状态次序为 `[δp_map, δv_map, δθ_right_body, δbg, δba]`。生产 Jacobian 的非零块为 `H_v=A Rᵀ`、`H_θ=A[Rᵀv]×`、`H_bg=A[l_k]×`。研究测试通过生产 `inject()` 做中心有限差分，对四种姿态/运动状态、全部 15 个误差坐标、Kistler x-only/y-only/xy 三种行选择以及多档步长逐项比较，最大绝对误差 `7.2491e-8`，小于冻结的 `1e-6` 门槛。测试只验证线性化和误差注入的一致性，不验证真实 TF、传感器时间、噪声相关、可观测性一致性或性能收益。

`DelayedReplay::step()` 在 Kistler Header 更新处使用当时 snapshot 的 held IMU 角速度做杆臂速度补偿。这个角速度源与 IMU 传播输入存在潜在共享噪声关系，当前更新没有显式的过程/观测噪声交叉协方差；量化影响尚未进行。已有状态 P 中的 `bg` 不确定性不得再作为独立噪声简单加进 R。NM7 报告里的两组外参对应相对杆臂约 `[1.692,0.172,0.144] m`（旋转一致时）；当前通用 YAML 与 SIM-1 专用参数不同，因此新回放前仍必须导出运行时参数。这里没有发现足以判定杆臂或时间模型错误的实测反例。

## 按用户问题给出证据结论

| 问题 | 状态 | 结论 |
|---|---|---|
| `states.csv` 时间戳是否错误、影响多大？ | VALID_POSITIVE | 源码把 ROS `now()` 写作状态时刻；同次 MCAP 证明典型约 +3.9 ms。旧 runner 单窗口改这一字段使 10 s 末位置改变 6.8–12.2 cm。 |
| NM6/NM7 全更新差异首个可复现根因？ | INSUFFICIENT_EVIDENCE | 时间标签是已证实的重大差异源；尚未用 native 同步分支定位首个分歧，不能称唯一根因。 |
| 原生控制臂逐事件一致性？ | NOT_RUN | 未取得包含所有 estimator/replay 管理状态的同步 fork。 |
| NM7 五窗解耦修复后是否仍成立？ | NOT_RUN | 当前时间标签反事实只覆盖 85.8 s 且仅旧 runner，不重跑五窗增益置零。历史五窗只保留为未合格的研究内部信号。 |
| 姿态行还是 gyro-bias 行贡献较大？ | NOT_RUN | 没有 Gate 1，K1/K2 未执行。 |
| Kistler 速度准而位置仍漂移的原因？ | INSUFFICIENT_EVIDENCE | 车体速度观测不直接锚定全局位置/绝对航向；小航向/偏置误差可在高速弯积分为横向漂移。但当前数据未在合格分支中分离“正常可观测修正”与“错误信息注入”。 |
| 时间、杆臂、共享噪声、可观测性？ | INSUFFICIENT_EVIDENCE | 时间标签问题已证实；Jacobian无明显公式错误。真实更新时间差、杆臂闭环、共享噪声量级和航向不可观方向信息累积均待 native 事件级数据。 |
| 正常固定 LiDAR 融合收益？ | NOT_RUN | Gate 1/Gate 2 未通过。 |
| LiDAR 中断漂移及恢复副作用？ | NOT_RUN | 未运行。 |
| 值得进入真实 Seed 闭环的候选？ | INSUFFICIENT_EVIDENCE | 本轮没有合格候选；不进入闭环。该结论只是否定当前证据的晋级资格，不否定未来最小受限增益方法。 |
| 生产封顶下 0.2 m Source 独立收益？ | NOT_RUN | NM7 旧样本不能代替本轮副线所需的生产 5000 点封顶复核；副线不阻塞主线。 |
| 仿真/实车适用边界？ | INSUFFICIENT_EVIDENCE | 时间记录缺陷和公式/Jacobian属于工程实现；漂移收益与增益消融只来自仿真研究分支，未获得实车绝对精度或 20 Hz 资格。 |

## Gate 状态与验证

- Gate 1：NOT_RUN/未通过资格；first divergence `NOT_RUN`。
- Stage 2 Jacobian：VALID_POSITIVE，最大误差 `7.25e-8`。
- Stage 3 K0–K3：NOT_RUN（Gate 1 阻断）。NM7 五窗旧数值含 145.3 s Yaw 回退，不能单看 XY 晋级。
- Stage 4 独立多时长验证：NOT_RUN。
- Stage 5 固定观测正常/中断：NOT_RUN。
- Stage 6 文献与闭环：NOT_RUN；不因本轮阶段提前开展。
- Stage 7 Source 副线：NOT_RUN。
- 验证：聚焦 Jacobian 测试通过；全部 9 个已构建 CTest 项通过（需将 NM8 build 的 `libeskf_core` 放在 `LD_LIBRARY_PATH` 首位，并加载 ROS/现有消息依赖）；Python 语法检查通过；`git diff --check` 通过。首次 CTest 尝试的 `test_adapters` 缺少 VectorNav 生成库，属于环境加载问题；纠正依赖路径和核心库优先级后 9/9 通过。

外置机器可读结果、详细源码审计、预注册计划、时间配对记录及原始输入哈希见 `/media/ltc/新加卷/autoeagle/phase_nm8_kistler_coupling_2026-12-12/`。生产工程、默认配置、原始 bag 与地图未改。
