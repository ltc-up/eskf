# T2 文献调研：多帧一致性、故障隔离与鲁棒融合

范围：面向 15 维 ESKF（IMU + Kistler 光流速度 + 轮速 + 6D LiDAR 位姿观测）的多帧异常检测、故障隔离、鲁棒更新、短时运动参考与状态恢复。重点回答：在创新序列强自相关、正常创新远小于配置 R 的条件下，哪些方法有成熟依据、哪些参数必须在本数据集上经验校准。

## 1. 多帧创新一致性检验

记 k 时刻观测残差 $\varepsilon_k = z_k - h(\hat x_k^-)$，新息协方差 $S_k = H_kP_k^-H_k^\top + R_k$，白化创新 $\nu_k = L_k^{-1}\varepsilon_k$（$S_k=L_kL_k^\top$），NIS $d_k^2=\varepsilon_k^\top S_k^{-1}\varepsilon_k$。

**快照 χ²/NIS 检验。** 若 H0 下创新为白、零均值、协方差与 S 一致，则 $d_k^2\sim\chi^2_m$，门限取 $\chi^2_{1-\alpha,m}$。这是现有 ESKF 的 22.4577 门限（$m=6$）的来源。缺点被反复指出：对突变敏感但对缓变故障不敏感，机动时误报高，且存在单帧检测延迟（[MDPI Sensors 25(12):3753](https://www.mdpi.com/1424-8220/25/12/3753/pdf)；[ITM Conf. 综述](https://www.itm-conferences.org/articles/itmconf/pdf/2026/12/itmconf_eeic2026_02010.pdf)）。它只给出标量幅度，**没有方向**，无法区分是纵向、横向还是姿态通道异常。

**双侧 CUSUM。** 对带符号白化创新（或某一通道）：
$$g_k^+=\max(0,\;g_{k-1}^+ + \nu_k - k_s),\quad g_k^-=\max(0,\;g_{k-1}^- - \nu_k - k_s),$$
$g^\pm>h$ 报警。$k_s$ 为死区（对小于 $k_s$ 的均值偏移不累积），$h$ 控制平均运行长度 ARL0。对已知方差的高斯均值偏移，其增量是简化对数似然比；Page（1954）与 Basseville & Nikiforov（1993, *Detection of Abrupt Changes*）给出 ARL 与检测延迟近似：漂移 $\delta$ 下延迟约 $h/(\delta-k_s)$，误报随 $h$ 指数下降。CUSUM 在 GPS/INS 中已有成熟应用：ENAC 将 Kalman 创新序列送入 CUSUM，指出它对已知方差的高斯变化最优、对模型误差稳健，顺序检测可用性优于快照 RAIM（100% vs 97%）（[HAL](https://enac.hal.science/hal-01021671v1/file/92.pdf)）；KTH 用 CUSUM 对冗余导航模块残差做检测以压低误报，并演示轮滑检测（[Sundvall & Jensfelt, ICRA 2006](https://www.csc.kth.se/~patric/publications/icra06-paul.pdf)）。ION NAVI 的“累积创新监测器组”专门量化缓变故障的检测时间与检测时位置偏差（[NAVI 69(1) navi.507](https://navi.ion.org/content/navi/69/1/navi.507.full.pdf)）。工程上常见参数为漂移 $k_s\approx0.5\text{–}1\sigma$、阈值 $h\approx 4\text{–}10\sigma$，并按通道独立配置。

**滑窗 χ² / AIME / GLRT。** 对窗口 $W$ 求和 $\sum_{i=k-W+1}^k \nu_i^\top\nu_i \sim \chi^2_{Wm}$，或对窗口均值做检验（AIME 外推）。窗口越长对小偏差越敏感，但独立同分布假设越难成立；RTK/INS 综述明确警告窗口内相关会改变有效自由度（[MDPI Electronics 14(12):2505](https://mdpi-res.com/d_attachment/electronics/electronics-14-02505/article_deploy/electronics-14-02505.pdf?version=1750409871)）。**SPRT** 用对数似然比的双阈值 $A,B$ 控制两类错误，Wald 近似给出 ARL，但对模型与方差假设同样敏感。

**面向本项目的关键结论：** NIS 是标量，CUSUM 应作用在**带符号、按通道白化**的创新上才能给出方向；窗口/累积检验的阈值不能直接取 $\chi^2$ 分位数，因为实测创新严重自相关（横向 lag-1 ≈ 0.91、yaw ≈ 0.97），有效样本量远小于名义样本数。

## 2. 多传感器导航的故障检测与隔离（FDI）

RAIM/FDE 体系提供了一套可直接借用的结构：全局 χ² 检验（检测）、子集 χ² / W-test（Baarda data snooping，隔离）、解分离（solution separation）与保护级（protection level）。其前提是**单故障假设与冗余观测**；IIT NavLab 用逐星归一化创新在单一紧耦合 KF 内完成检测—识别—剔除，并量化漏检（[ION GNSS](http://www.navlab.iit.edu/uploads/5/9/7/3/59735535/gnss_satellite_fault_detection_and_exclusion_for_integrated_gnss_ins_systems_ion_gnss__bk.pdf)）。对 LiDAR 单源而言，RAIM 式“子集排除”没有多卫星冗余，但“快照检测 + 顺序确认 + 隔离 + 再入”的状态机结构仍适用。

近期工作把 CUSUM 与状态机结合：AIAA 2026 的 SmallSat FDI 对六个残差通道各用泄漏 CUSUM，并以 HEALTHY/SUSPECT/FAULTED/DEAD 持久性状态机限制误报（[AIAA 2026-2623](https://arc.aiaa.org/doi/10.2514/6.2026-2623)）；数字孪生通道级 CUSUM 用 Welford 在线估计正常统计量，并分别维护故障起始与结束统计量（[IEEE 11718818](https://ieeexplore.ieee.org/abstract/document/11718818/)）；UAV 完整性框架用 NIS χ² 门控 + 累积变化统计区分突变与缓变欺骗，并对来源分级隔离/再入（[MDPI Drones 10(10):738](https://www.mdpi.com/2504-446X/10/10/738/pdf)）。**隔离策略**包括硬拒绝、降权、限速率、短时保持，文献一致认为硬拒绝在正常机动时误报代价高，故多采用降权/软门控 + 连续正常样本确认后再入。这与本项目 `rejection`/`recovery_confirmations` 的既有设计方向一致。

## 3. 鲁棒更新

- **Huber / IGG3 M 估计**：以残差核函数 $\rho$ 替代二次代价，权函数 $\psi(r)/r$ 对大残差降权；Huber 阈值 $c\approx1.345\sigma$ 是常用默认。IGG3（杨元喜）按标准化残差分三段（正常/可疑/粗差）分别取权 1、降权、0。
- **自适应 R / 协方差匹配（IAE）**：用滑动创新协方差估计 $\hat S$，反解 R 或缩放因子；对缓变故障有效，但会“学习”进故障，需与检测器解耦。
- **Student-t / 高斯混合观测模型**：用重尾分布吸收离群，VB 推断可在线估计自由度；计算量高于 Huber 但仍是 $O(m^3)$ 量级。
- **KDE 软门控**：滑窗高斯核密度估计归一化创新能量，得到通道相关软门控权重，报告“保守协方差”性质，15% 污染下 RMSE 明显优于 χ²-EKF/Huber/VB-Student-t（[MDPI Sensors 26(18):5921](https://www.mdpi.com/1424-8220/26/18/5921/pdf)）；最大相关熵/自适应核带宽用于列车定位（[MDPI Electronics 15(13):2811](https://www.mdpi.com/2079-9292/15/13/2811/pdf)）。

复杂度：6 维观测下每次更新 $O(6^3)$，100 Hz 下可忽略；CUSUM 每通道 O(1)。真正的工程成本是**参数校准与验证**，而非算力。

## 4. 短时运动参考与车辆运动学约束

车辆非完整约束（NHC）假设机体横向/垂向速度为零，是 LIO 抗漂移的常用伪观测；但在高速、大侧滑、激烈机动时模型失配，横向滑移可达 10–30 cm 量级（[MDPI Electronics 15(18):4332](https://www.mdpi.com/2079-9292/15/18/4332/pdf)）。改进方向包括学习型可靠 NHC（NHC-LIO, IEEE Sensors J. 2023）、横向加速度约束与在线车辆修正因子（[He et al., ICRA 2023](https://ieeexplore.ieee.org/abstract/document/10161093)）。

**独立性问题必须写清楚：** 由 IMU/Kistler/轮速做短时递推、再与 LiDAR 相对运动比较，看似“互相校验”，但三者共享 IMU 零偏、标度、时延与安装角误差；高速弯道中 0.6° 的航向误差在 50 m/s 下即产生约 0.5 m/s 的横向漂移。因此该参考只能检测**超出共享误差模型**的 LiDAR 异常，不能作为绝对真值；其阈值必须由正常数据上的残差分布确定。这与 T0 观察到的中断期横向漂移速率一致。

## 5. 中断后的状态恢复与再入

恢复的核心是**协方差一致性**：coasting 期间 P 应随预测增长；若 P 被低估，恢复更新会产生大跳变（本项目的 update jump 本质是“先验误差已大、P 相对仍小”），若 P 高估则收敛慢。检验手段是恢复后一段时间的 NIS/NEES 与创新白化程度，而非单帧是否被接纳（T0 中首个恢复帧 NIS=4.9、6 维下完全一致，说明协方差与更新本身正确）。

VINS-Mono 的失败恢复范式值得借鉴：以跟踪特征数、位姿/速度突变、零偏跳变作为失败判据，触发后回到初始化并开启新的位姿图段，靠回环再把两段连起来；Multi-VINS-Fusion 报告恢复更快（[VINS-Mono, T-RO 2018](https://ar5iv.labs.arxiv.org/html/1708.03852)）。对 ESKF，对应做法是：故障确认后隔离 LiDAR、保留 IMU/速度预测，恢复时要求连续正常观测 + 创新统计回归正常，再逐步恢复权重（fade-in），避免单帧大修正。DelayedReplay 下检测器状态必须进入快照（`LidarObservationManager::State`），否则迟到事件重放会出现“决策不可复现”的修订不一致；中断边界应重置累积统计量，防止跨越长间隔的伪累积。

## 6. 非 i.i.d. 创新下的经验校准

实测创新自相关意味着名义样本数不等于有效样本数。常用修正为 $N_\text{eff}=N/(1+2\sum_{k\ge1}\rho_k)$（自相关时间；[Wang et al. 自相关时间方法比较](https://www.researchgate.net/publication/47637799_A_Comparison_of_Methods_for_Computing_Autocorrelation_Time)，Geyer 1992）。工程上更稳妥的流程是：

1. 仅在**正常数据**上计算白化创新的经验分位数/ARL，用块 bootstrap 或按航段分块重采样保留自相关结构；
2. 阈值由误报预算反推（如要求正常 100 s 回放 0 次报警，或 ARL0 ≥ 10^4 样本），并用**独立窗口**（不同航段/不同速度区间）验证；
3. CUSUM 死区 $k_s$ 取白化创新标准差的经验倍数（而非 0.5 的教科书值），阈值 $h$ 用正常数据蒙特卡洛/分块重采样校准；
4. 多域标定与有限样本分位数修正可参考多 GNSS 周跳检测的做法（[MDPI Electronics 15(18):4209](https://www.mdpi.com/2079-9292/15/18/4209/pdf)）。

必须承认的理论边界：慢变偏差一旦被滤波器吸收，创新会衰减，任何基于创新的检测器都会变“盲”；此时只能依赖短时参考或外部一致性。T2 实测的正常创新远小于配置 R，正说明“按 R 的理论 σ 设阈值”会严重低估异常、也说明必须用经验分布而非 χ² 假设。

## 7. 对 SIM-6B 的设计含义

**有文献依据、可直接采用：**
- 对**带符号白化创新**做逐通道双侧 CUSUM（Page/Basseville；ENAC、KTH 的 GPS/INS 实践），因为 NIS 标量无方向。
- 检测—确认—隔离—再入的持久性状态机（AIAA 2026、UAV 完整性框架），再入要求连续正常样本。
- 检测器状态纳入 `LidarObservationManager::State`，中断边界重置，保证 DelayedReplay 可复现。
- 故障确认后短时隔离 LiDAR、以 IMU/Kistler/轮速桥接，恢复时软权重 fade-in（VINS 恢复范式 + 鲁棒更新文献）。

**必须在本数据集上经验校准、不能照搬：**
- 白化创新标准差、CUSUM 的 $k_s,h$、滑窗长度：由正常数据分位数/ARL 与独立窗口确定；不能取 χ² 分位数或 1σ 教科书值。
- 由于 lag-1 自相关 0.9+，窗口/累积检验的有效自由度需按 $N_\text{eff}$ 折算，或以分块重采样直接定阈值。
- 单帧 0.5 m 跳变与 0.15 m 持续偏差的检测边界：文献只能给出方法，不能保证灵敏度；需如实报告漏检。

**不能仅凭文献假定的：** 短时参考的独立性（共享 IMU/速度误差，高速弯道漂移 ~0.5 m/s）；慢变偏差被吸收后的可检测性。这两点必须在结果文档中作为方法边界明确写出，而非用文献掩盖。

**参考文献（精选）**
- Page, E.S., *Biometrika* 1954；Basseville & Nikiforov, *Detection of Abrupt Changes*, 1993.
- Sundvall & Jensfelt, “Fault detection for mobile robots using redundant positioning systems,” ICRA 2006. https://www.csc.kth.se/~patric/publications/icra06-paul.pdf
- “Detecting Slowly Accumulating Faults Using a Bank of Cumulative Innovations Monitors,” NAVI 69(1). https://navi.ion.org/content/navi/69/1/navi.507.full.pdf
- CUSUM on GPS/INS innovations, ENAC. https://enac.hal.science/hal-01021671v1/file/92.pdf
- GNSS Satellite FDE for Integrated GNSS/INS, IIT NavLab. http://www.navlab.iit.edu/uploads/5/9/7/3/59735535/gnss_satellite_fault_detection_and_exclusion_for_integrated_gnss_ins_systems_ion_gnss__bk.pdf
- “Integrity Monitoring and Fault Detection in Integrated Navigation Based on the KF Innovation Sequence,” ITM 2026. https://www.itm-conferences.org/articles/itmconf/pdf/2026/12/itmconf_eeic2026_02010.pdf
- AIAA 2026-2623, Deputy-Centric FDI with leaky CUSUM. https://arc.aiaa.org/doi/10.2514/6.2026-2623
- MDPI Sensors 26(18):5921, adaptive KDE soft gating. https://www.mdpi.com/1424-8220/26/18/5921/pdf
- Qin et al., VINS-Mono, T-RO 2018. https://ar5iv.labs.arxiv.org/html/1708.03852
- He et al., Continuous-Time LiDAR-Inertial-Vehicle Odometry with Lateral Acceleration Constraint, ICRA 2023. https://ieeexplore.ieee.org/abstract/document/10161093
- MDPI Electronics 15(18):4209, multi-domain-calibrated cycle-slip detection. https://www.mdpi.com/2079-9292/15/18/4209/pdf
- Wang et al., “A Comparison of Methods for Computing Autocorrelation Time.” https://www.researchgate.net/publication/47637799_A_Comparison_of_Methods_for_Computing_Autocorrelation_Time
