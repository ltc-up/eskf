# 分阶段最小实验、验收与停止条件

## 1. 实验原则与本轮状态

本轮仅研究审查+已有CSV只读统计。下列是**实验前设计**，尚未执行配准候选、诊断probe或回放。先锁定输入、train/holdout、指标和判据；不根据结果改门槛。没有独立GT的实车只报告机制/相对/代理，不作绝对精度胜负。

SIM-0正常managed单点检查已做：4597帧fitness≤1.0482，4/10边界无机会。因此暂不运行该问题的固定观测A/B。若其他既有正常run有真正决策差异，再对其同atomic流做单变量managed on/off；它不是E0前置门。

## 2. 已有输入与精确缺口

| 资料 | 已有内容与用途 | 不能补造 |
|---|---|---|
| SIM-1 B / SIM-0 | `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../SIM-1/eskf_ndt_omp_full2/`；GT、atomic、真实ESKF Seed、events/profile、freeze config | manifest未记录精确Deskew scan/ROI快照；由轨迹重建ROI不等于原target；GT物理参考点契约沿SIM1/3，约+.23m共同差不反拟合 |
| I10-P5/S1 | [9帧清单](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../phase_i10p5_s1_seed_observability_2026-12-07/fixed_inputs/selected_inputs_with_controls.csv>)，13209/13734/22620/22718/23166/38645/41264/41388/47400；保存fused scan、ROI、真实H1 ESKF Seed及Header | 原backend是CUDA，作为当前OMP诊断输入可用，不能称OMP历史原输出复现；无GT |
| S1/P2补测 | fixed Scan/ROI/Seed及合法ROS CUDA contract验证，邻域/扰动已有响应 | 不重跑已有13点小扰动网格；不把finite-domain分支变化当恢复准确率 |
| SIM8B Loop44 B0/M1/M2 | 真OMP闭环Seed/Match/Prior/Post、managed决策；516.806–518.005s/宽窗历史事件 | 无连续绝对GT，未索引到同窗精确scan/ROI不得强称固定输入可复配；已有25高F统计直接继承 |
| O1/O2与20261017固定输入 | 既有Gaussian/贡献/错误分支、密度/邻域因果反例 | 多为CUDA/生产EKF Seed或proxy，不能拼成真实ESKF连续错误Seed序列 |
| G1静止失败 | 原始/atomic/Seed数据存在 | 289.188/418.646/426.314s精确Deskew/ROI缺失已确认；899别窗冻结集不替代 |

对9帧PCD只做存在性/哈希检查见本阶段`fixed_inputs_inventory.json`，不搬动原数据。对连续真实ESKF错误Seed序列，优先复用已有capture覆盖；若缺，明确需最短前缀定点采集，不能用错误NDT final充当Seed。

## 3. 第一项实验 E0：固定T的残差—支持—影响分解

### 3.1 为什么先做它

目前不知道“F很高的点”是否仍在NDT求解中有显著作用，亦不知道KISS尺度在DIRECT7有限支持内能改变多少pair。直接实现自适应门可能无动作、重复已有指数抑制，或删掉必要的单侧弱约束。E0把这三种情况以很少输入区分，是比新闭环更直接的新增证据。

### 3.2 输入、对照和变量

选S1 **6帧**：22718、23166、41388及其正常控制22620、38645、41264；13209作为独立退出码/迭代边界旁证，13734/47400暂不加入扫描。逐行使用原scan/ROI/Seed quaternion、Header、map版本；固定随机seed与float转换。只建立一次原OMP Gaussian target和NN树。

E0a先按**post-preprocess source**做mask，隔离点组成；每帧只用原始、均匀随机保留50%、固定左右两个半平面各保留一侧、一个预先登记方位缺块（点数与随机臂匹配）。mask规则在结果前冻结，不挑效果最好的角度。T分别固定为真实Seed与该帧原backend Match，不运行新优化；后者只是一个evaluation pose，**不是独立正确姿态**。

E0b地图失配仅选一帧：预先按source高覆盖空间块删除target局部支持，记录bbox/hash；因为Gaussian统计也会改变，单列模型变化，不与只删source混为单变量。另用既有合成平面/双墙加已知刚体变换验证分析量的方向意义，合成量不能升级实车结论。

E0c从已有profile提取连续真实Seed/Match做KISS原式shadow：先正常训练后连续异常/恢复，不更改配准。独立复用SIM8B稳定+1m分支/正确纠偏Oracle构造δ序列；输出scale/history，不把Oracle误差标签塞进候选。完整点输入不在时，仅报告τ变化，不能声称改变了对应。

### 3.3 输出与资格校验

逐frame/mask/T保存：Nsrc、方位/距离占比、PCL F分解ΣπgFg、median/P90/P95/P99/max、尾部对Σd²贡献、NN距离截断前后差、有效Gaussian source比例、pair数及多命中分布、q/指数权重、空间分组g/H、弱方向与贡献集中度、A固定/自适应τ的shadow支持变化。

“有害梯度”不能仅按残差命名：无GT时只称异常/高影响；GT或已知合成变换下才计算更新方向是否偏离真修正。分组g有抵消，报告向量与删组前后解算方向，不只用范数排名。

已有runner [fixed_frontend_compare](</home/ltc/flyagle/eskf_localizer/research/i10p5/fixed_frontend_compare.cpp:56>) 可加载固定输入，但不输出OMP逐pair影响。最小新工具是**独立只读probe**：复用实际OMP target Gaussian/查找/score表达式，导出两个固定T的支持/贡献；不改生产/core优化逻辑。资格要求：全量原source的score、g/H（可取得时）、NN F与native getter一致；去计时的原align终点/次数/score零行为变化。若没有可用原g getter，明确只能重建score/支持，先用固定关联有限差分验证g，不能声称严格H资格。不要为E0新加高频ROS字段。

### 3.4 预登记决策与停止

- E0有效性：所有6帧source/ROI/Seed/Header身份可核验；同T全量分组F重构相对误差≤1e-6，点数/NN denominator完全一致；CPU/float规约差单独量化。不能满足则工程无效，先修分析工具，不进入候选。
- 若删点后F改变但T固定，证明**组成效应可发生**；不说真实异常已由缺块解释。若F变化对应的pair几乎没有梯度影响，**停止用额外距离门“修复F”**。
- 若A shadow门在正常/异常两类全都无动作，停止A，不缩τ直到触发。若主要删掉正常侧弱约束而不分离高影响异常，同样NO-GO。
- 仅当至少两个不同帧/结构的已知合成或GT控制表明，预定τ可降低异常方向贡献并保留有效约束，才允许E1；实车proxy可辅助机制，不替代GT条件。
- 事件窗无精确输入/缺GT判别时标I，允许补**一个必要短窗采集**，不扩整圈或参数扫描。若E0只支持解释、未显示可操作收益，交付负结果即可停止。

E0预算：6帧×少量固定mask×2 evaluation poses，2种现成尺度shadow；不做大规模align、不重跑原历史899或1206帧。

## 4. E1：单候选固定输入配准

### 4.1 前置条件与最小采集

只有E0支持候选A才做。SIM0如缺精确tuple，用已有 [ResearchSnapshotCapture](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/include/lidar_ndt/research_snapshot_capture.h:24>) 在隔离研究overlay进行**正常短前缀+一个高速弯/一个目标损伤短窗**的定点capture；记录scan原始布局、预处理source、ROI或map支持身份、首次消费Seed/Pprior、同步统计、map版本；所有派生数据外置。现capture保存的是preprocessed之前fused scan与snapshot，source重现需相同预处理/RNG；它不保存原三LiDAR来源，缺项不得补造。

优先从GT确认的12个base scans构造最小集合：4正常直道、4弯道、4高速弯；每帧共享正常与一个预登记缺块/地图失配输入，对照组完全相同损伤。真实错误ESKF Seed若已捕获则保留连续序列；若无则受控平移/Yaw扰动仅作次级盆地测试，明确不能代替真实错误反馈。避免全方向全幅度网格。

### 4.2 三臂及诊断

A0原NDT-OMP；A1固定支持τ；A2同支持公式+自适应τ。map/source/res/epsilon/step/threads/Seed/时间均一致；不改NDT核、R、P、quality gate。先运行A0重复两次以建立重复性容差，再各候选一次；只有不确定/新变更才补重复。耗时重复单独运行，精度输入不随实测耗时改变。

报告初始/最终score、F、关联身份与比例、g/H方向、step/iteration/exit、Match相对GT连续误差、正确保留/错配/UNKNOWN、Seed→Match修正、每段耗时与内存。新支持score不可直接对原score裸值判优，最终在共同原目标评价，但GT仍为主。

### 4.3 预登记研究验收阈值

以下是本阶段**研究晋级阈值**，不是车辆安全边界。赛道压线阈值须由实际边界/车宽/参考点提供，当前资料不闭合，暂不伪造。GT定义、Frenet、姿态误差沿SIM1/3，不做事后时间/杆臂拟合。

| 项 | 晋级要求 / NO-GO |
|---|---|
| 正常保留 | 不能新增GT明确错误帧；正常Match XY P95增加≤.01m、Yaw P95增加≤.02°（还须超过A0重复性噪声才判差） |
| 目标收益 | 预登记困难窗横向或XY P95至少改善max(.02m,10%)，另一个轴/Yaw不显著恶化；不能只看score/收敛数 |
| 错Seed/纠偏 | 原来能回正确分支者不能被更紧τ阻断；至少一个目标真实错误Seed事件得到更小GT误差且另一独立控制不回退；单个扰动成功不晋级闭环 |
| 标签 | 连续误差为主；研究统计约定GOOD=XY≤.5m且\|Yaw\|≤.3°，WRONG=XY≥1m或\|Yaw\|≥1°，中间/无GT为UNKNOWN。该标签只用于分层，不能作上线安全认证 |
| 错分支反例 | 稳定共同偏移不能被尺度自证GOOD；若候选是前端改善而无分支分类，明确保留UNKNOWN，不宣称拒错；任何新增GT错误输出NO-GO |
| 自适应独立价值 | A2须优于A1的目标精度/鲁棒性，且污染/正常约束不退化；否则停止在线history，不能只证明“过滤有用”便宣称自适应有用 |
| 实时增量筛选 | 额外诊断关时，相对A0 P95≤2ms、P99≤5ms；峰值内存/target重建开销记录。未达则不进入完整20Hz验收 |

阈值如因已有repeatability/GT精度证明不可分辨，应在任何候选结果揭晓前修改并存审计记录；不能在看到候选后放宽。

## 5. E2：固定观测融合

只在E1匹配误差有清晰收益后，把新旧Match流分别喂相同IMU/Kistler/Wheel/初态/事件顺序/GT，ESKF默认更新方程与baseR冻结。前端改变当然使Match数值不同，但每个后端候选对照必须用**同一atomic流**；若以后单独试R/准入，必须在该相同流下做A/B。

复用 `research/i10p3/run_fixed_backend.py` 和SIM8B固定事件工具，记录ROS arrival和Header，两者不互换；事件replay按既定序列，不能让算法实测时长改变输入时钟。检查最终后缀decision revisions、Header态prior/post、实际R/P/S/K、Joseph修正，不用frontier差替代单次观测修正。

E2正常全窗XY RMSE/P95和高速弯横向P95不允许>max(.005m,2%)退化、Yaw P95不允许>.02°退化；目标困难窗至少10%误差改善，且没有新的WRONG/长拒绝污染。无益/收益被后端抵消便停止闭环推进；不得为保住前端候选临时调R/P。

正常恢复只要求误差稳定收敛，记录恢复曲线、方向和控制相关影响，不规定1–2s硬恢复。baseR恢复证据直接复用SIM8B，不再跑同一Oracle。

## 6. E3：真实NDT-OMP+ESKF闭环

仅E1/E2通过且正确修正/错误共同分支反例覆盖后进行。每帧记录消费时Seed及Header、target版本/年龄、Match、prior/posterior、σ/τ/history版本、质量原因、实际R/P/NIS/K/δx与下一Seed。后端修订不追溯伪造已用前端history。

先短目标窗（含预滚/恢复），后正常完整SIM0；只有需要实车20Hz长尾/泛化才扩Loop44。SIM0与实车分开验收，实车无GT仅作鲁棒/时序与工程参考。不得把GT注入候选或仅录了目标窗中间一段仍称有效。

闭环晋级仍以E2同精度界为底线，且高速弯横向P95目标从既有约.345m至少降10%（同GT定义/掩码下比较，绝对约.311m仅作历史量级）；还需全程轴误差、P99/max和目标异常事件未增加。当前+.23m共同纵向差受GT物理点不确定性限制，收益必须在同一冻结契约下报告，不反拟合校准。

## 7. 实时性验收：先诊断、再预算

分项clock用steady-clock，物理时效用sensor Header。记录预处理、地图关联/target重建、优化、quality/F NN、filter update、DelayedReplay、排队和端到端age的mean/P50/P95/P99/max；每段计时边界写入manifest。对CPU占用、RSS、GPU contention/峰显存采样，不能把整体桌面显存当候选增量。

| 指标 | 研究门槛 / 当前限制 |
|---|---|
| 20Hz处理 | 同输入原基线为对照，完整service P99≤50ms作为初筛；必须同时统计>50ms次数/最长连续超时、队列最大深度/随时间斜率、mailbox/同步丢帧。P99过关但长期积压仍失败 |
| 长尾max | 全部报告，不藏启动/target重建；异常任务/启动与steady-state分列。max偶发>50ms须有无积压/恢复证据，不能仅凭平均值验收 |
| 100Hz输出 | 报Header/steady双间隔、P99/max与missing槽；研究正常窗新增>30ms间隔或增加丢槽即退回分析，不能从“formal_100hz=true”推连续 |
| DelayedReplay | 单次与累计重放P95/P99/max、后缀长度、callback队列等待；新history/payload不能导致无界缓存 |
| 执行平台 | 本机CPU线程/affinity/GPU/并发负载记录；SIM0 10Hz的align max53.142ms本身不证明20Hz失败或成功；需要真实20Hz输入的完整链 |

精度与实时性是双门；更准但实时尾部退化、或更快但误差恶化，都不默认启用。压线率需要可信赛道边界/车辆外形；缺失则标NOT_MEASURED，不能以横向步长平滑替代。

## 8. 运行前预检与有效性分类

复用SIM8B `preflight_replay.py`，其输出根目前硬编码SIM-8B，下一阶段只允许小型参数化为本阶段外置目录，不能绕过路径校验。正式前核对：

1. ROS Jazzy及正确research overlay、runtime库SHA/LD_LIBRARY_PATH研究目录先于生产，backend实际atomic字符串、完整config_file生效。
2. DDS隔离0–232、残留节点/player/publisher数量、唯一clock、use_sim_time=true、消息QoS与Header/storage范围、bag时长/预滚/目标末端/恢复全覆盖。
3. 地图路径/hash、ROI/Seed对应时刻、topic频率/完整性、历史500ms与最大真实延迟、snapshot capture队列容量和drop。
4. 先静态检查与最短smoke，确认matcher ready/地图/initialpose匹配订阅；初始pose使用bag时钟、按规范先发布再trigger，按需要短预滚Wheel/IMU；GlobalInit不启动。
5. 外置卷挂载/最小读写、足够空间、输出不覆盖；build/capture/log/PCD均在本阶段外置目录。

每run归类：VALID_POSITIVE、VALID_NEGATIVE、ENGINEERING_INVALID、INSUFFICIENT_EVIDENCE；对未覆盖目标、候选未激活、缺核心观测不计算法效果。candidate_active单列，不能把0动作误认成不伤害/成功拒错。

## 9. 结果如何决定方向

E0“F变但优化影响不变”→仅解释evaluator敏感性，不改匹配或融合。E0“高影响局部异常可分离”→A；“主要丢方向结构”→C诊断；“真对应超出预测支持且可由先验解释”→B shadow。任何路线只改善内部质量分数却无GT位姿收益→停止。三路均无新增有效信息→结论为保持原OMP+固定baseR，保留UNKNOWN及证据缺口，不强产候选。
