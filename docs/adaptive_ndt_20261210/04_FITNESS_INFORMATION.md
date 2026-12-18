# NDT fitness、匹配质量信息与压缩审计

## 1. CPU fitness 的准确数学含义

当前wrapper在OMP `hasConverged`后调用不带max_range的 `getFitnessScore()`（[NdtRegistration::Impl::alignCpu](</home/ltc/flyagle/eskf_localizer/experimental/lidar_ros/src/ndt_registration.cpp:175>)）。PCL实际实现为 [PCL::getFitnessScore](</usr/include/pcl-1.14/pcl/registration/impl/registration.hpp:134>)：

`F(T,S,Q;a) = [Σ_{i∈I(a)} min_{q∈Q} ||Tp_i−q||²] / |I(a)|`，

`I(a)={i: NN_squared_distance_i≤a}`；未传参时a为double最大值，正常非空target/有限source下几乎所有source都计入，**单位m²**。API参数名max_range容易误导：实现直接和平方距离比较，并非先将米阈值平方。无计入点返回double最大值；循环没有将“无对应点”独立作为有效支持比例返回，正常调用依赖target/kd-tree先建立成功。

- source是deskew融合后ROI/voxel/RandomSample的源点，非全部三路raw点。
- target是当前immutable local snapshot中的下采样map点，用PCL点NN树；不是DIRECT7 Gaussian均值。
- 位姿是最终T，非Seed、Prior、Posterior；PCM/ENU参考一致性仍要验证。
- 默认不截断大距离，少数远离地图的点可通过平方项支配均值。
- 缺少支持计数/分位数/空间来源时，一个F不能解释误差来源。

## 2. 不等价的七类量

| 量 | 数学/工程意义 | 不能推出 |
|---|---|---|
| optimizer score S | 多Gaussian指数项累积，依赖res/outlier模型/支持集合，最大化 | S大即绝对正确、与PCL F单调 |
| Gaussian likelihood近似 | 特定分布模型/关联下的相对支持 | 真正全局posterior或多模态概率 |
| transformation probability | OMP score/source_count；有代码注释其归一化常数不全局准确 | 已标定“匹配正确概率” |
| PCL fitness F | 最终点到raw map NN的MSE，m² | 小F必定正确、F等于位姿方差 |
| g/H | 本帧固定关联/参数chart下的导数/曲率，含二阶残差项 | H必SPD、H⁻¹必协方差、满秩必正确分支 |
| converged | 后端停止契约，CPU与CUDA迭代上限语义不同 | GT精度、已达驻点、局部最优或全局最优 |
| NIS | 在当前P/H/R及相关性假设下的观测一致性 | 观测绝对正确、预测无偏、R已校准 |

CUDA final native score/normalized quality通常还使用best Gaussian/全source归一化，与优化器多Gaussian和式不同。GICP的Mahalanobis sum、FAR适配器最终欧氏对应平方**sum**、实验MSE如果分母不同也不能比较裸数值。

## 3. “缺块为何使fitness巨大变化”：可证伪分解

固定T和Q，把保留的source按扇区/距离/LiDAR来源分组：`F=Σ_g π_g F_g`。此分解是分析工具，不是新质量综合评分。

| 因素 | 固定T/Q下应发生什么 | 复配后可能新增什么 |
|---|---|---|
| 点数单独变化 | 所有点重复k倍，均值严格不变；均匀随机删点期望不变但方差变大 | voxel采样/RNG或求解权重变化可改变T |
| 空间覆盖变化 | 删除低残差近处/某侧点会提高F，删高残差点会降低F，位姿完全不需改变 | 约束中心/力臂变化、局部盆地改变 |
| 单侧几何丢失 | F可能升/降/不变 | 横向或Yaw信息减弱，耦合方向改变；误差可能滞后增长 |
| source异常残差 | 少量远点对平方均值影响大 | NDT指数已压制部分远点，F可很差而NDT梯度影响小 |
| 地图局部失配 | 同点残差与有效Gaussian支持都可能变；若只是删地图，NN距离单调不减 | 失配面仍能产生强但偏置梯度 |
| NN关联范围/分母变化 | 截断后conditional mean可能更低；miss处理错误会数值虚低 | 与位姿无关，属于evaluator语义变化 |
| 位姿错误 | 某些点残差增加；重复几何下也可小F | 稳定错分支可具备大量支持与满秩H |
| target snapshot变化 | 即使scan和T相同，边界/下采样/ROI变化也可改变F | 局部图中心受Seed反馈形成耦合 |

**不能把“点数减少”本身当作F升高的充分解释。** 对point subset均值的变化不确定；要先固定T/Q看残差组成，再解除T观察优化影响。实车当前单个高F窗没有独立GT，不预判正确Match或缺块根因。

数学例子（非真实实验）：90%点距离.2m、10%点距离10m，F=10.036m²；删掉后一组后F=.04m²，T未变。删除原低残差组则F升高。这个例子只说明均值对组成/长尾敏感，不为实际缺块解释背书。

## 4. 后端数值可比性的严格条件

CPU PCL最近点与CUDA bounded voxel-NN可以在**同source、同target支持、同T、同分母且搜索有完整证书**时数值可比。历史固定30帧ring10与PCL差≤1.94e-5m²已经验证，无需重跑。不能把此结论推广到不同前端输出位姿或不同ROI。

当前CUDA `ndt_gpu_matcher.cpp` 的sum除neighbor_found_count（历史旧实现曾除source_count）；`pcl_fit_score_complete`仅miss==0，不能证明max-shell未达到未证NN最优边界。**必须同时保存miss与unproved/max_shell_hit**，否则“PCL-like”不等于unbounded PCL。历史shell6分类没有退化亦不等于每帧exact。

优化目标score、native quality与GICP sum没有跨后端共通标度。即便两者都是欧氏MSE，map density、source composition、gate分母不一样仍不能沿用4/10阈值。backend精确标识和availability是证据的一部分。

## 5. 信息在哪里生成、在哪里丢失

| 信息 | 当前生成/保留情况 | 向后端传递 | 获取成本 / 建议 |
|---|---|---|---|
| 每LiDAR点数/起止时间/同步差 | deskew前可直接计算；同步只约束Headers | XYZI后来源/时间丢失 | O(N) decode已有遍历计数，低；用sidecar，不必立刻改IDL |
| 方位/距离覆盖 | 融合source仍可算，已无法精确归属LiDAR | 不传 | O(N)固定bins，低；缺块与count分开 |
| 原始扫描完整性 | 字段/时间检查存在；无完整packet缺块认证 | 不传 | raw packet/driver evidence可能额外依赖；不能从点数少直接判缺包 |
| source raw/ROI/sample计数 | profile有raw/source | atomic无 | 已有profile复用，低 |
| map路径/hash、snapshot版本/中心/年龄 | LMM/profile有大部分；hash由运行manifest | atomic无 | sidecar按id/Header/target版本，低 |
| Gaussian有效支持点比例 | OMP关联循环知道哪些source命中 | CPU wrapper correspondences通常不可用 | core只读计数O(pair)，中；“点比例”和“pair/source”分开 |
| 关联距离/重叠 | NN fitness树已查，但仅sum | atomic仅F | 顺手累计hist/quantile，O(N)，分位可固定hist；完整排序O(NlogN) |
| 残差median/P95/P99/长尾质量 | 现无标准最终输出 | 无 | 固定T离线复用NN，低；CPU在线额外NN可能贵，避免重复算F |
| Gaussian q/指数权重 | 现有computeDerivatives每pair可得 | 无 | core诊断中；不能只算Euclidean tail便认定有害梯度 |
| 空间/来源对g/H贡献 | 算法内部可分解，历史CUDA曾有逐voxel | OMP不传 | O(pair)按bins归约，中；全pair日志大量I/O，仅离线 |
| 优化H、轨迹、g | OMP getter有H/位姿数组，CUDA有更丰富诊断 | CPU wrapper不填、IDL无 | getter低成本但需本帧完整性；每轮trace必须core插桩并校验零行为变化 |
| raw map normal/厚度/密度 | NDT原始成员/特征分解建图时已有部分 | 未按稳定语义导出 | 固定图离线缓存，中；raw与regularized谱分开 |
| 方向性弱约束 | 历史CUDA O1/O2有且验证局部意义 | 当前OMP/IDL无 | 6×6分解便宜，chart转换/支持资格不便宜；不急着接R |
| 线搜索trial/终止细分 | CPU返回converged和次数，真实循环开关默认false | 不传 | core退出码只读中；不能套CUDA GLL状态 |
| Seed-Match delta | profile可算且已有 | atomic未显式携带Seed | 低；与NIS创新相关、不能当独立绝对证据 |
| Prior/Posterior/R/P/H/K/Replay最终决策 | ESKF optional trace/matrices存在 | 诊断配置默认关 | 已有工具复用；150D/15×15矩阵高频I/O和snapshot内存单独计时 |
| 输入covariance | ROS pose36保留 | adapter仅provenance | 有但未标定；乘25不会使当前实际R乘25 |
| 独立GT/绝对分支 | SIM-0有，Loop44没有 | 不应在线进入候选 | GT离线评分；工程轨迹只给相对/代理证据 |

历史Phase BG已提取过三LiDAR的方位/距离/空间占据统计，见 [final_contracts.json](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../phase_bg_far_lio/audit/final_contracts.json>) 的spatial_representatives；优先复用这些表来制定mask，不能为了换研究阶段再审原bag。当前XY ZI丢来源的判断不否认历史raw派生统计仍可使用。

## 6. 信息独立性、判别能力与预算

- F、residual分位数、inlier比例来自同一个点集；可以解释组成，不能作为多个独立投票。
- g/H/normal/support描述局部形状及哪部分驱动求解。H条件数还受单位、点数、正则和耦合影响；归一化特征长度必须冻结。位置/角度裸混合特征值无共同物理尺度。
- Seed-Match、NIS和运动闭合共享prior/IMU/Kistler信息。重复一致不提高独立绝对证据量；SIM8B已展示相对锚点不能保证绝对分支。
- 输入完整性与优化残差是不同层的信息：packet缺块可独立说明输入损伤，但本身不证明位姿错误。
- 固定地图的离线raw几何能补回regularization抹平的弱方向，但重复地图别名不因局部normal稳定而消失。

本轮不生成综合质量分数、不增加状态机。诊断优先sidecar+已有runner。常规候选增量先设P95≤2ms/P99≤5ms作研究预算，须实测而非按复杂度认定；全pair trace和逐轮GPU同步只用于离线，不进入默认20Hz链路。端到端验收见实验计划。
