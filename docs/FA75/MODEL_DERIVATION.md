# FA75 运动过程与信息分配

## 状态、坐标与离散化

赛车可在坡道上滚动、俯仰、回弹、倒车及侧滑。后轴沿车体 y 方向近似无侧滑只在部分轨迹成立。沿 x 的正负速度、垂向速度、姿态和两个偏置都保留。高速、转弯或横向假设失效时只用原有惯性过程和实际观测。没有独立锁停态。

状态为地图系 IMU 原点 p、v，体到图旋转 R 和体轴偏置 bg、ba。右扰动顺序为 \((\delta p,\delta v,\delta\theta,\delta b_g,\delta b_a)\)。设后轴到 IMU 为 \(\ell\)，到光学测点为 \(k\)。则

\[
p_r=p-R\ell,\quad v_r=R^Tv-\omega\times\ell,\quad
h_o=A(R^Tv+\omega\times(k-\ell)),\quad \omega=\omega_m-b_g .
\]

A 取光学传感器安装轴的有效行。Wheel 取 \(v_{r,x}\)。SIM 中 \(\ell=(1.465,-0.172,0.353)\)，\(k=(3.157,0,0.497)\) m。资格侧速沿用现有车轴对齐假设。换装光学传感器时需验证旋转外参和有效行。

令 \(f=f_m-b_a,\ U=\exp([\omega]_\times h/2), V=U^2,\ R_m=RU,\ a=R_m f+g\)。保持上一个 IMU 样本至本次事件，原过程给出
\(p'=p+vh+ah^2/2,\ v'=v+ah,\ R'=RV\)，两偏置均值保持。定义
\(A_\theta=-R_m[f]_\times U^T,\ B=R_m[f]_\times J_r(\omega h/2)h/2,\ J=J_r(\omega h)h\)。
源码 src/kalman_filter/imu_propagation.cpp 对应的误差传播为

\[
d=A_\theta\delta\theta+B\delta b_g-R_m\delta b_a-Bn_g+R_m n_a,
\quad\delta p'=\delta p+h\delta v+h^2d/2,\quad\delta v'=\delta v+hd,
\]
\[
\delta\theta'=V^T\delta\theta-J\delta b_g+Jn_g,\quad
\delta b_i'=\delta b_i+w_i .
\]

各状态和噪声项系数分别构成 F 和 G。噪声协方差为
\(\operatorname{diag}(q_g/h,q_a/h,hq_{bg},hq_{ba})\otimes I_3\)，q 为各密度平方。预测 \(P'=FPF^T+GQG^T\)。不再用不同步长的 OU 投影取代这一步。相同保持样本被事件切分时，原核心的白噪声离散近似仍存在。

## 有限信息的车辆先验

在适用区间，用一个零均值、有有限方差的后轴横速先验替代横向速度重写。其残差、雅可比和方差为

\[
r=-e_y^Tv_r,\quad
H=e_y^T[0,R^T,[R^Tv]_\times,-[\ell]_\times,0],\quad R_c=0.02^2 .
\]

这是行驶约束，未添加任意方向的零速度、静止比力或角速伪测量。未把 Kistler 数值重复当成预测输入。Kistler 和 Wheel 保持原仲裁，实际融合的横速用杆臂移至后轴后仅作为冲突证据。与 [Brossard 等的车辆惯导方法](https://arxiv.org/abs/1904.06064) 及其 [NumPy 滤波源码](https://github.com/mbrossar/ai-imu-dr/blob/master/src/utils_numpy_filter.py) 一样区分惯性过程与车体方向约束。这里有真实光学速度，且不假设垂向无运动，未采用其训练模型。

资格按 IMU Header 更新。IMU 间隔不超过 25 ms，已融合纵速不老于 100 ms。进入和维持边界分别取 7/8 m/s、0.09/0.14 rad/s，连续 250 ms 才合格。约束沿用 47.5 ms 最小间隔，100 Hz 下通常为 20 Hz。额外冲突量为

- 预测后轴横速绝对值达到 0.04 m/s。
- IMU 点体轴速度导数 \(f+R^Tg-\omega\times R^Tv\) 的 y 分量绝对值达到 0.20 m/s²。该量用于否决，未把角加速度未知时的 IMU 点加速度解释为精确后轴加速度。
- 100 ms 内有新鲜横速且其 0.15 s 低通幅值达到 0.02 m/s。
- 横向比力相对本次资格起始样本变化超过 0.04 m/s²。已合格时触发后暂停横速先验 1 s 加一个最短更新间隔，给累积横移留出响应时间。重新合格和实际再次更新可不同步。

上述取值是单路线与合成反例检验过的研究假设。比力差也可能由坡度、悬挂和传感器变化造成。即使缓慢侧动没有触发条件，系统仍有误约束风险。资格是硬判定，P 条件于已经选定的模型，未边缘化选择误差。连续先验间相关性、持有角速的杆臂噪声和历史 IMU 输入的相关性也未完全建模。不能把 20 Hz 先验当成 20 个独立传感器。

## 速度零值与地图

对仿真零码，只知道有符号速度落入约 \((-d,d)\) 的区间。Kistler 的 d 为 0.01，Wheel 的等效 d 约 0.00775 m/s。将零码内未知速度近似成对称均匀量，在线性化观测 R 上加 \(d^2/3\)。这是矩近似，原残差仍会向零拉动。没有恢复无符号 CAN 丢失的方向，没有引入仿真 VN 或 GT。精确区间似然应对 bin 积分，见 [Sukhavasi 与 Hassibi](https://arxiv.org/abs/0909.0996)。本轮未实现截断后验、非零码反量化或量化误差时间相关模型。实车分辨率需重新核实。

重复视角产生公共地图偏差。只在 LegacyFixed 完整六轴、无 robust 变体、已合格且纵速幅值 s 小于 1 m/s 时，用
\(c=1+9\exp(-s/0.1)\)，
\(T_{xy}=I+(\sqrt c-1)nn^T\)，
\(R'=TRT^T\)，n 为水平车身横轴，T 其余为单位。先用原 R 在副本检查物理门控，通过后只提交一次更新。上限对应把 10 Hz 的一秒同视角横向信息近似折为一次，速度尺度对应相邻帧约 1 cm。它是有上限的经验折扣，无法由滞后一阶相关直接推出，也不能消除长期共享误差。资格恢复后该折扣可先于横速先验恢复。真实纵向和姿态观测通道保留。

## 协方差、重放与输出

\(S=HPH^T+R,\ K=PH^TS^{-1},\ L=I-KH\)。Joseph 更新后以
\(T_r=\operatorname{diag}(I,I,J_r(\delta\hat\theta),I,I)\)
重置，\(P^+=T_r(LPL^T+KRK^T)T_r^T\)。切换无额外状态映射。门控 NIS 上限 10.827566 用于横速先验。无手调增益或清零交叉项。

对二维入口位置克隆，令 X 为当前状态对入口的互协方差、B 为入口方差。传播 \(X'=FX\)，更新 \(K_c=X^TH^TS^{-1},\ c^+=c+K_cr,\ X^+=T_r(X-KSK_c^T),\ B^+=B-K_cSK_c^T\)。后轴水平位置雅可比 J 取 \([I,0,R[\ell]_\times,0,0]\) 前两行。相对协方差 \(JPJ^T+B-JX-X^TJ^T\)。迟到观测从快照恢复资格、比力参考、暂停时刻与估计，按 Header 重算。只统计提交事务，原 R 检查副本不参与克隆。初始化和重定位新建资格。M 为当前 Raw 减修订后入口，C 为入口修订，D 差额来自原输出反馈。没有给 D 赋 Raw 协方差。
