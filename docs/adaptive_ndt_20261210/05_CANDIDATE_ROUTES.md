# 适配性、可辨识边界与候选技术路线

## 1. 统一问题定义

这里把质量拆成四个独立问题：**输入可用性、局部求解/约束、地图内绝对分支、融合统计一致性**。同一帧可以输入不完整但位姿正确，也可以局部约束很强却落在错误绝对分支。UNKNOWN是缺少可辨识证据的结论，不是一个要继续堆规则消除的故障状态。

| 场景 | 必需证据 / 可回答问题 | 当前边界与候选作用 |
|---|---|---|
| 正常云+正确Seed | 同Header GT、Match/prior/post误差、决策/实际R | SIM0有系统基线；当前正常4597帧无4/10机会，优先看真实匹配/纵向偏差与弯道 |
| 缺块+正确位姿 | 固定T/Q的分组NN residual、删点mask、GT | 区分组成变化和位姿误差；不要求高F必拒绝 |
| 单侧约束丢失 | raw几何支持、可比较chart的方向信息 | 测方向，不用局部秩认证绝对分支 |
| 临时障碍/地图失配 | 哪些source与Gaussian产生异常且有高实际梯度影响 | 自适应support/结构选择可能保留有效约束；需证明NDT已有指数衰减不够 |
| 正确Seed+错误Match | GT标签、配准轨迹/支持贡献、后端实际污染 | 不以小修正/高inlier认证；观察能否在前端减少错配 |
| 错Seed+正确Match | 已知错误prior、正确Match标签、实际恢复 | 不能用“大Seed-Match”直接拒绝；历史统计不能阻止必要纠偏 |
| 错Seed+错Match | 连续真实Seed、共同偏移反例 | 允许尺度统计污染测试；小delta依然可能错 |
| 稳定错绝对分支 | 独立绝对信息或可辨别的地图支持变化 | 现有相对闭合/局部H不足时UNKNOWN；候选不能承诺自动识别 |
| 高速弯/退化 | GT Frenet/yaw、方向贡献、延迟/队列 | 先证明Match改善，再固定观测、最后闭环；平滑不等于更准 |

## 2. 七个迁移落点逐项审查

| 落点 | 数学意义 / 当前代码 | 历史覆盖与收益假设 | 判断 / 成本 |
|---|---|---|---|
| 关联搜索范围 | OMP DIRECT7或radius决定候选Gaussian集合；KISS距离只过滤候选，不自动增大搜索体积 | 邻域/分辨率/Gaussian边界已有CUDA负例；错误Seed basin未统一改善 | 需要明确信息缺口，不先扫DIRECT27/radius；core+缓存中高成本 |
| 有效关联与异常残差 | 在实际点—Gaussian项中选择支持；区别point count与pair count | 现无KISS尺度受控NDT实验；需先证当前被保留异常对g有实质影响 | **优先E0，条件候选A**；sidecar低/core单项中 |
| 目标鲁棒核与尺度 | 对残差构造M-estimator或改变Gaussian指数宽度 | NDT指数本已redescending；再加核可能重复降权，扩大Gaussian也可能增强错分支 | 不能直接复制Cauchy/GM；延后，必须同时推g/H与score且冻结关联消融 |
| Seed搜索/收敛范围 | 基于先验误差椭球决定搜索支持/initialization | 小扰动/多尺度/多basin大量历史，已有负结果 | 不开multi-seed新研究；候选B只提出有界搜索支持，不保证跳basin |
| 自适应结果质量 | 用过去δ改变最终F阈值 | 无新绝对观测；SIM8B错分支反例已限制相对统计 | **不推荐**，不是本轮候选 |
| 准入与融合权重 | F/δ/P映射R或override质量拒绝 | C1/C2/anchor/R/P缺默认收益，已有Oracle/baseR | **不推荐重开**；新前端结果先固定R验收 |
| 方向R/不确定性 | raw normal/J构局部信息，校准成pose error cov | O1/O2局部V，PhaseL/M统计/闭环I，H严谨性失败 | 诊断可用、直接R暂停；真正标定成本高 |

## 3. 排序及研究价值

| 优先级 | 路线 | 当前可进入阶段 | 成本 / 数据依赖 / 部署 |
|---|---|---|---|
| 0 | E0固定T残差、支持、贡献及KISS shadow | 立即值得做的下一项实验，详见06；本轮未执行 | 已有PCD/Seed，离线分析；精确OMP贡献需小型只读probe资格校验，无生产部署 |
| 1 | A：有界自适应点—Gaussian支持尺度 | 仅在E0显示可分离的有害贡献且门有动作时，才开发最小candidate | core单个distance predicate与scalar history，O(pair)额外比较；默认关，R不变 |
| 2 | B：因果预测协方差辅助关联支持 | 必须先解决首次消费prior、chart与时间，先做shadow coverage | 6×6协方差传递、point projection、bounded voxel enumeration；中高成本 |
| 3 | C：固定地图预计算结构可靠度/代表数据 | E0发现厚面/混合几何驱动异常时才做 | 离线PCA/halo缓存；先诊断，再一个结构权重，非重写MAD |
| 暂停 | D：前端pose R统计标定/方向融合 | A/B/C改善后且GT、相关性可闭合再立项 | 训练/留出、bias、多模态与cross-correlation成本高；不直接用H⁻¹ |
| NO-GO | δ自适应fitness门、trace(P)放宽fitness、anchor重启、继续调P/R | 无新增辨识机制 | 不开发 |

本阶段没有任何候选获得“可默认启用”的结论；优先级代表证据价值，不是有效性排名。

## 4. 候选A：有界、保留Gaussian尺度的关联支持

### 4.1 数学定义与区别

从KISS保留米制点位移尺度δ；NDT中对应对象是Gaussian，不能只按到均值的距离删掉合法长平面点。先定义每个有效voxel的固定支持椭球 `E_v={z:(z−μ_v)ᵀ C_v⁻¹(z−μ_v)≤c_g}`。`c_g`是**几何模型支持约定**，不是绝对定位概率；C含表面空间形状与正则，不等于测量噪声。

理想额外判据为 `dist(Tp_i,E_v)≤τk`。低成本保守外包络可取

`||Tp_i−μ_v|| ≤ a_v + τk, a_v=sqrt(c_g λmax(C_v))`。

这个球包含E_v膨胀τ的集合，避免只复制ICP `||e||≤3σ`误删沿长轴合法点；但可能非常宽松，**如果E0表明几乎没有变化就停止A**。exact ellipsoid距离作为离线敏感性对照，不立刻把迭代投影开销加进每pair。

`τk=clip(3 σk, τmin, τmax)`，σ来自此前帧model deviation。先固定`c_g/τmin/max`于训练段与地图支持几何，在留出前锁定；不在目标错误帧上调到恰好通过。tau与F单位m²不同，与NDT q单位也不同，不做数值等同。

A仅在现有DIRECT7的pair集合内加支持限制，**不扩大DIRECT7、不改resolution、Gaussian统计、优化器、epsilon、Seed、地图、后端R/P**。每次score/g/H评估必须用同一predicate，不能g/H过滤但score不滤；边界仍为piecewise模型，不能许诺光滑优化。target预计算a_v缓存，runtime增加距离比较和小量归约。

### 4.2 核心假设及负效应

假设异常地图对应在Gaussian尺度之外，又对当前优化有足够影响；此前尺度在新帧仍有预测价值。若NDT指数已经把这些pair梯度压到近0，A没有新增作用；若真正错误对应来自强重复面，A保留它们；若τ过小则阻断错误Seed→正确Match修正；τ太大无动作。单侧几何少时删pair更可能恶化方向约束。E0必须先回答这些问题。

### 4.3 历史不重复与最小改造

历史CUDA q门/leaf/邻域改变过支持，但没有证明该**米制、含Gaussian extent、历史有界尺度**的单项机制有效。它不是换名字重复q50扫描，也不是重开GICP。代码落点是OMP关联循环 [NDT-OMP 点与多 Gaussian 累积](</home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp:296>)，新增diagnostic reason/pair计数与一个frame scalar参数；不要求更改atomic schema，sidecar携带σ、τ、来源与有效性即可。

最小消融三臂：A0原OMP；A1固定τ（同几何predicate）；A2自适应τ。A1先判断关联过滤本身有没有收益，A2再判断自适应是否提供增量。若A2≈A1且没有鲁棒性收益，保留较简单结果，不为“自适应”名义增加历史状态。

## 5. 可信统计的边界：不另造质量状态机

原KISS/FAR历史不是可信标签。不能用最终接纳、低F、低NIS或低δ自证正确。建议逐级而非直接上线学习：

1. **shadow原式**：使用真实连续Seed/Match按源码累积，不参与决策，观察异常历史对后续τ的影响；这不是候选有效性。
2. **固定训练尺度**：离线正常/带GT训练形成固定σ，用完全留出错误分支测试，验证“改变关联”本身；GT只离线标签，不进入部署逻辑。
3. **有界在线实验**：只有前两步支持才试FIFO/robust history。记录`history_before`，本帧结果仅影响下一帧；输入不完整、matcher invalid、时间/地图epoch改变时停止更新或按明确定义reset，不能把未知当0。工程完整性只筛掉已知坏样本，**不能认证绝对正确**。
4. 初期把history冻结作保守baseline，并设物理/训练依据的τ上下界；原累计、有限窗、冻结只对比一项，不一起扫超参数。闭环若统计被共同偏差污染，返回固定尺度/UNKNOWN并判候选失效，不自动无限放宽。

不能以“大δ”作为冻结唯一条件，否则正确纠偏被排除、坏共同偏移反而被学入。若部署缺少可信样本来源，而A的收益完全依赖GT挑选历史，**A仅Oracle上界、部署NO-GO**。

若在线history参与前端，DelayedReplay不会自动重算过去已执行配准。必须存前端实际使用的history/version和Seed；后端修订决策不追溯伪造前端历史。只要history更新依赖最终后端接纳，就出现时序/回滚复杂度；本轮明确不推荐这类耦合。

## 6. 候选B：预测不确定性到点空间/搜索支持

对于IMU原点状态和base点q，`y=p_i+R(q−l)`，右姿态误差给 `J=[I,-R[q−l]×]`。以**首次消费时刻、尚未融合本帧Match**的pose P计算 `Σ_y=J P_pose Jᵀ + R Σ_q Rᵀ + Σ_map_model`，保留P_pθ。若做相对运动，仅用对应过程误差P且标明不覆盖既有绝对偏差；本地图固定在map中，不可把相对/绝对covariance混用。

搜索support可按ellipsoid与voxel AABB相交产生候选，或用保守球界 `r_i=c sqrt(λmaxΣ_y)`；上限限定最多枚举voxel数/物理距离，超出报告UNKNOWN。**这确定候选支持，不是把P加进NDT pose R**。必须先同T下检查真对应coverage与错误对应增长，再试配准。地图Gaussian shape C_v不应被再次加入为“map定位方差”；若仅用于形状评分要与map mean error区分。

信息重复的精确风险：若scan解算中加入prior penalty，估计的Match误差v会与prior误差e相关，设 `C=Cov(e,v)`，标准松耦合独立假设S=HPHᵀ+R不再完整，应有 `S=HPHᵀ+HC+CᵀHᵀ+R`、`K=(PHᵀ+C)S⁻¹`。当前接口没有C；因此**不在低成本B中加入prior优化项，也不把posterior H逆当独立R**。仅用prior作候选搜索仍有selection bias，需GT覆盖/更新一致性检验，不能宣称完全独立。

## 7. 候选C与D的限定

C可预计算固定图raw normal/厚度/支持密度，先比较regularized Gaussian弱方向与真实面结构；若E0显示混合/厚面强驱动错误，再用一个离线结构权重或数据代表策略单独消融。历史FROBENIUS已失败，不换常数重试；map block必须有halo并固定预计算版本。C目标是抑制不可靠几何，不是“给法向好看的面更大置信R”。

D需要区分局部条件covariance、地图误差、系统bias与branch mixture。有GT时先检验残差均值、coverage、axis/cross校准和训练留出，必要时估计残差相关的sandwich cov；局部H逆无法覆盖错分支。没有可靠的统计模型/GT便保持固定baseR；不以触发更多更新或让NIS更漂亮作为收益。
