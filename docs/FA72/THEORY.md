# FA72 理论审计

## 估计量的含义

令 Iτ 表示接收时刻 τ 已提交的信息，包含因果门控、传感器身份和迟到数据。令 t0 为确定的物理入口时刻。在线入口估计为 E[p0|Iτ0]，当前估计为 E[pk|Iτ]，历史入口重新估计为 E[p0|Iτ]。在同一坐标系与同一入口定义下，M=E[pk|Iτ]−E[p0|Iτ]，C=E[p0|Iτ]−E[p0|Iτ0]，因此两者之和等于当前估计减在线入口估计。在线性高斯模型下是条件均值，ESKF 中是依赖线性化及门控的近似。M 是估计的相对位移，C 是对过去位置的修订。两者不能单独等同真实运动或真实地图偏差。

若原始实时发布状态与同信息集的当前状态不同，须保留额外项 E[pk|Iτ]−pRaw_online(k)。最终物理历史可能含在线发布时尚未收到的测量。不能把该历史的 M、C 与在线 Raw 直接相加而省略此项。若用实际在线当前边缘和同一信息集的历史克隆，当前项为零。D 的反馈差 eD=pD−pRaw_online，故发布 D 的净变化为 M+C+eD(k)−eD(0)。所有投影采用固定入口轴。PTP 和绝对路径不能相加。

在 SIM，e_motion=M−(pGT(k)−pGT(0))，e_origin=E[p0|Iτ]−pGT(0)。二者相加为当前 Raw 绝对误差。GT 仅用于评估和离线窗口定义。实车无绝对真值，GPS1 与相对 LiDAR 各有误差，不能据此判定地图真实偏差。

## 被动历史克隆

在入口令 c=h(x0)=p0−R0 l 的水平分量，J=[I,0,R[l]×,0,0] 的水平两行。Pxc=Pxx Jᵀ，Pcc=J Pxx Jᵀ。联合矩阵初始奇异是正常现象。克隆仅保留历史随机变量，不产生新观测。固定克隆在传播时 Pxc⁻=F Pxc，Pcc⁻=Pcc，过程噪声与克隆独立时成立。

对原观测 H、R，S=H Pxx⁻ Hᵀ+R，Kx=Pxx⁻HᵀS⁻¹，Kc=Pcx⁻HᵀS⁻¹。克隆增量 Kc r。联合 Joseph 用 Haug=[H,0]，右扰动 reset 用 diag(T,I₂)，T 为原 ESKF resetJacobian。在线性模型和相同更新集合下，当前边缘与原滤波完全相同。克隆均值在地图水平欧氏空间，历史姿态不再作为自由变量更新。J 在入口姿态线性化，后续当前 J 随当前姿态变化。

同一信息集下，令 A=Jk Pxx Jkᵀ，B=Pcc，U=Jk Pxc，则 Pdelta=A+B−U−Uᵀ。固定横向轴 n 下取 nᵀPdelta n。轴由入口估计选定时，本诊断条件于该轴，不把轴的不确定度包含进来。若需要随机轴，须增广其雅可比和交叉项。不能以两个边缘 P 之和替代互协方差。Pdelta 的统计解释依赖噪声相关性和模型正确性，尤其 NDT 重复地图误差可能未建模。

## 回放信息集

DelayedReplay 将迟到事件插入历史并重演后缀，原始实时发布不会随之改写。它保留有限历史快照，不能自动提供长停车的完整平滑互协方差。被动克隆需要随回滚恢复，重演相同事件，包含状态注入的 reset。最终物理历史只给离线重建，不能冒称实时条件分布。若缺少完整事务或发布时刻的对应关系，应分别报告离线同信息集结果和在线差项。

RTS 平滑由后向增益利用未来数据修订历史，须保存预测、转移及相应切空间映射。固定滞后限制可修订时间。Schmidt 方法可以保留相关性同时不更新部分均值，不能代替本任务要求的历史入口重新估计。随机克隆本身不提供相对测量，增加状态不会改变原始实时绝对输出。

## 速度及接口

后轴体速为 Rᵀv−(ω−bg)×l，地图固定轴速度为 nᵀ(v−R((ω−bg)×l))。估计速度、传播位置增量、观测位置注入应分别记账。NHC 的速度残差可建立非零稳态，直接位置修正来自交叉协方差。单次增益是直接贡献，不能代表该来源对未来轨迹的独立因果作用。

一个持续更新的 map 位姿若同时承担绝对修订与严格物理运动积分，就存在结构性冲突。可显式区分连续 odom 与全局 map 的变换，仍须处理变换修订对规划和控制参考的影响。D 的位置与物理速度不必严格积分一致。REP-105 定义 map 可跳变、odom 连续，不保证绝对准确或有限时间消化修订。

## 参考

- Roumeliotis 与 Burdick 2002 [原文页面](https://authors.library.caltech.edu/records/enrkd-zam24)，DOI 10.1109/ROBOT.2002.1014801。
- Mourikis 等 2007 [原文页面](https://authors.library.caltech.edu/records/kkk2y-9br90)，DOI 10.1109/TRO.2007.900610。已下载并阅读 Caltech 发布的两篇原文 PDF，核对克隆与相对观测交叉项。
- Rauch、Tung、Striebel 1965 [Maximum likelihood estimates of linear dynamic systems](https://doi.org/10.2514/3.3166)。
- Särkkä [Bayesian Filtering and Smoothing](https://users.aalto.fi/~ssarkka/pub/cup_book_online_20131111.pdf) 第 9 章。
- [OpenVINS StateHelper](https://docs.openvins.com/classov__msckf_1_1StateHelper.html) 的 clone、EKFPropagation、EKFUpdate 与边缘化。
- [NASA Navigation Filter Best Practices](https://soma.larc.nasa.gov/lws/pdf_files/14%20NASA_TP-2018-219822%2C%20Navigation%20Filter%20Best%20Practices.pdf) 的 consider filter。
- Simon [受约束滤波综述](https://doi.org/10.1049/iet-cta.2009.0032) 讨论约束投影和软约束，约束成立须另有证据。
- [REP-105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst) 的 map、odom 语义。
