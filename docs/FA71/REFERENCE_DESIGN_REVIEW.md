# 成熟方法与实现审查

源码快照见外置 `references/`，提交号见 `references/versions.json`。以下为源码或文献审查，未将参考系统接入本车。

|参考及固定版本|实际入口与机制|对本项目的边界|
|---|---|---|
|Blom & Bar-Shalom，1988，[DOI](https://doi.org/10.1109/9.1299)|原文公开 OCR 核对 Markov 模式转移、条件混合、似然与模式概率递推。OCR 公式排版有损，正式公式以 DOI 原版为准。|需要可信的模式模型和可区分似然。没有证明停车模式可辨识，不引入 IMM。|
|Simon，2010，[DOI](https://doi.org/10.1049/iet-cta.2009.0032)|全文 §2.7 system projection 将模型投影到满足约束的空间，§2.8 soft constraints 允许约束误差，§3 讨论非线性约束。|约束需真实成立，投影后完整协方差及不可观方向必须保留。后轴相对位移约束不等于已知地图坐标。|
|Koller & Frese，2021，[论文](https://www.mdpi.com/1424-8220/21/12/4164)，Boxplus-IMM `4f610967b8b9d3ed5b7110db7019d2acbc8ca57b`|BPIMM.h:262–305 的 weightedCovarianceSum 使用切空间变换及均值散布外积。interaction 混合分支，calcCS 归一化。|数学库及示例，不是本车静止部署证据。完整 IMM 必须在共同切空间混合，并承担重放开销。|
|robot_localization jade `a99af0e35abd0adb8f833a33350d578a2abdc0df`、rolling `b1e373177cc8190f2a424243a73a1023c882140f`|FilterBase::computeDynamicProcessNoiseCovariance 以速度模构造对角矩阵，位姿 Q 块乘速度模平方。开关默认关闭。rolling Ekf::predict:397–436 仍执行 FPFᵀ 加 dt·Q。|不能消除速度等交叉项传播，也不能证明惯导 IMU 噪声应随速度清零。|
|PX4 `ff4e7f18ac6200b948a73c5e6960f2e71918f88b`|gps_control.cpp 的 controlGpsFusion、controlGnssPosFusion、controlGnssVelFusion 管理资格、创新和复位。OutputPredictor::calculateOutputStates / correctOutputStates 分离输出传播与历史修正。|航空器模型与传感器假设不同。可借鉴健康与输出分离，不能据此认为存在后轴静止过程。|
|ArduPilot `a9392fd12fa8e37126432302e41b6c0a761e0152`|AP_NavEKF3_PosVelFusion.cpp 的 SelectVelPosFusion、FuseVelPosNED、ResetPosition 管理来源、创新检验和重置。|多 lane 与来源切换需要独立可辨证据。本轮不移植。|
|OpenVINS `69488123ed9362dd44b6f28e7f4680abbff1442b`|UpdaterZeroVelocity::try_update 用 IMU 残差、卡方及可选图像视差检查构造更新，包含速度检查。|零速辅助观测与改变传播不同。相同 IMU 重复使用存在相关性。无可直接照搬的赛车停车过程。|
|FAR-LIO 本地 `ef20510316ad1f8dbf2e428e4a193f700493eccd`|tam_state_estimation 的 submodules/state_machine.hpp 管理有效位。kalman_filter/base.hpp:74–136 的 update_measurement_covariance_matrix 维持 R_configured、R_adaptive、R_decay；有效位变化时对位置和姿态块设上限并衰减。该段按 POS、ORIENTATION 遍历，不构成速度轴恢复的证明。|参考异常恢复的职责分离。按调用周期衰减会依赖频率，不能直接用于本项目的物理时间资格或 IMU 过程。|
|Autoware core `483b0cab9a124193fd75a3b1c51799cd5480b50e`，本地对照 `ae6d4ac7cdaf4e8ac9d74760b48b0b8c67b4c4b4`|EKFLocalizer::predict_with_delay、measurement_update_pose、measurement_update_twist 使用平面预测和历史更新。生产衍生节点的实际改动见生产审计。|平面运动学可限制横向预测自由度，无法据此推断本项目可安全缩小 P。|
|IMM-LIO `b705bcbf5258ffedfc31f6c9d9472587fbd34efa`|IMM_lio.cpp 及 imm_form.hpp 使用多个运动分支、LiDAR 残差似然及模式概率。该入口对四元数系数直接加权，P_final 仅按概率加权分支 P，未显式加入模式均值散布项。|不能把这段混合当成通用流形一致性实现；不移植。|
|FilterPy `f8f1cfb9b3c4001fe1f0c9cdc1307beacfccb86f`|IMMEstimator.predict、update、_compute_mixing_probabilities、_compute_state_estimate 对欧氏状态进行模式混合，协方差含均值散布项。|数学库，非车辆部署方案。不同切空间需额外转换。|
|MATLAB trackingIMM [R2026b 文档](https://www.mathworks.com/help/fusion/ref/trackingimm.html)|公开接口规定模型转换、转移概率与 predict/correct。内部源码未公开。|只能核对接口，不能验证专有实现的内部细节。|
|NovAtel Inertial Explorer [官方文档](https://docs.novatel.com/Waypoint/Content/IE/Constraints.htm)|Constraints 描述车辆轴向约束，Updates 描述零速辅助。在线文档无可核验源码提交，本文以本次访问版本为限。|无法据公开界面确认内部过程 F/G/Q 或将其认作静止传播。|

完整 IMM 的共同切空间协方差应为 `Σ μᵢ(JᵢPᵢJᵢᵀ+δᵢδᵢᵀ)`。模式内噪声与模式选择不确定性不同。若未来评估概率资格，需按物理时间传播模式概率，处理缺测、重复及迟到，似然含维度和协方差归一化。相同 IMU、NHC、Wheel 和 NDT 不能被重复当作独立证据。本轮未进入理想候选实验，未实现 HMM 或 IMM。
