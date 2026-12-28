# FA71 独立理论审查

## 参考点与可观性

源码的 p、v 是 IMU 原点的地图系状态，R 为体到地图旋转，右扰动 R'=R Exp(dθ)，误差顺序为 dp,dv,dθ,dbg,dba。配置 imu_in_base_ 是后轴到 IMU 的体轴杆臂 l。后轴 p_b=p−Rl，v_b(map)=v−R((ω_m−bg)×l)。位置雅可比 J=[I,0,R[l]×,0,0]。后轴水平静止允许车体因悬挂回弹发生姿态变化，IMU 也可随杆臂运动。坡度并不要求重力沿车体 z 轴。保持水平后轴位置不等价于冻结 IMU 的全部状态。

真实静止的水平预测均值应不变，允许悬挂微动和模型误差。初始地图误差必须保留。水平协方差可以因绝对观测而收缩，因速度、姿态、偏置及过程噪声而增长，或在持续观测下达到稳态。P 的变化不等于实际位置误差。NDT 的时间相关偏差可在固定增益下导致位置持续变化，即使 P 不增长。

惯导名义传播 p+=v dt+1/2(Rmid(f−ba)+g)dt²，v+=(Rmid(f−ba)+g)dt，R*=Exp((ω−bg)dt)。实际 F/G/Q 见 src/kalman_filter/imu_propagation.cpp:24–116。横向位置方差包含带符号交叉项，不能只累加对角项。速度、姿态、偏置通过 F 影响位置；当前观测及 reset 亦改变其相关性。软 NHC 仅约束后轴侧向速度，不能表达纵向静止或零位移。

平面生产模型见 state_transition.cpp:39–94。其位置由有符号 vx 和 yaw+yaw_bias 推进。vx=0 时航向对位置一阶导数为零，直接位置 Q 为零，速度不确定度仍可经 A 的位置速度块传播。它没有独立横速自由度。该结构既可能符合滚动先验，也可能遗漏真实误差。必须用延迟互协方差与实际创新核对增益。

## 方法与边界

Simon 2010 [原文](https://www.researchgate.net/publication/224164483_Kalman_Filtering_with_State_Constraints_A_Survey_of_Linear_and_Nonlinear_Algorithms) §2.7 系统投影改变过程噪声及初始协方差以满足真实约束，§2.8 软约束承认近似误差，§3 非线性约束需考虑局部线性化。固定地图坐标不是已知约束。若约束的是相对位移，必须从最新后验开始映射并保留平移不可观方向及完整交叉项。重复伪观测与改变过程模型的统计假设不同。

FA35 的现有 stationaryPropagate 在 src/measurements/stationary_constraint.cpp:9–51 固定 IMU 的 p/v/R，仅增加偏置随机游走。delayed_replay.cpp:177–185 仅在 enabled 且 INERTIALLY_STATIC 使用。其假设会冻结真实杆臂运动，且维持旧速度值；静止惯性观测及后轴水平 ZUPT 是另外两类更新，不能当成同一过程模型。默认 stationary.enabled=false。未经过本轮数学和数据验收，不复用为正式候选。

Blom & Bar-Shalom 1988 [DOI](https://doi.org/10.1109/9.1299) 的 IMM 以 Markov 模式转移、条件混合、各模型似然更新概率。本次阅读公开全文的 OCR 文本及以下开源实现。原始排版公式以 DOI 版本为准。Koller & Frese 2021 [全文](https://www.mdpi.com/1424-8220/21/12/4164) 讨论流形均值与切空间协方差变换。Boxplus-IMM 的 BPIMM.h、QuatMixing.cpp 提供混合实现及对照。混合协方差须包括各模式均值偏差外积和切空间变换。若无可靠模式证据，不引入 IMM。

外部源码固定提交和文件见 references/versions.json。以下均为源码核对，未在本车运行。

- robot_localization rolling 与 jade 的 FilterBase::computeDynamicProcessNoiseCovariance 根据速度模构造对角矩阵并缩放位姿 Q 块。rolling Ekf::predict 在启用开关后仍执行 FPFᵀ+Q，不能据此声称静止 P 不增长。默认关闭。该方法不能直接替代惯导的姿态与偏置噪声。
- PX4 的 output_predictor 与 GNSS 控制分离输出跟踪和融合资格。ArduPilot AP_NavEKF3_PosVelFusion.cpp 进行来源检查、创新检验和复位管理。航空器约束及传感器假设与赛车不同，不能移植为停车过程。
- OpenVINS UpdaterZeroVelocity::try_update 以 IMU 残差、卡方、速度和图像视差检查构造零速更新。它属于观测更新，不能推断为地面车静止传播。
- FAR-LIO 使用模态有效性与协方差适配，详见 FA68 的本地源码审查。Autoware 的 ekf_localizer 使用平面运动和历史槽。二者没有证明适用于本项目的后轴静止过程。
- IMM-LIO 的 IMM_lio.cpp 和 imm_form.hpp 实现模型预测、似然与模式概率更新，适用性依赖其 LiDAR 残差与模型。FilterPy IMMEstimator 的 _compute_mixing_probabilities 和 _compute_state_estimate 使用概率混合及均值散布项。MATLAB trackingIMM 是商业工具接口，公开文档不能证明其内部实现。NovAtel 的 Constraints 和 Updates 文档分别描述车辆轴速度约束和 ZUPT，未公开过程模型实现。

模式内噪声与模式选择不确定性应分开。仅有模式概率并不能建立静止事实。若以后考虑概率资格，转移须按物理时间，未知与失效不得等同静止，似然须包含量纲和协方差归一化，避免复用同一传感器为独立强观测。本轮先做分账，不实现 HMM/IMM。

Blom & Bar-Shalom 原文公开 OCR 位于 [全文页面](https://www.scribd.com/document/652947698/The-interacting-multiple-model-algorithm-for-systems-with-Markovian-switching-coefficients)，已核对模式概率递推、交互混合与模式间均值散布。OCR 数学排版存在缺损，正式引文以 DOI 为准。Simon 2010 DOI 为 [10.1049/iet-cta.2009.0032](https://doi.org/10.1049/iet-cta.2009.0032)，Koller & Frese 2021 DOI 为 [10.3390/s21124164](https://doi.org/10.3390/s21124164)。具体实现入口和固定版本见 REFERENCE_DESIGN_REVIEW.md。

## 历史静止方案的复核

FA35-R 的共同入窗实验保留相同历史，D1 在三个 Loop44 窗口的后轴横向 PTP 从 18.054、5.465、1.569 cm 变为 2.315、2.424、12.765 cm。尾窗明显恶化，首笔修正分别为 11.51、65.87、126.90 mm。额外陀螺与完整惯性更新未带来实质位置收益。实验使用已有 hold 传播和零速更新，未证明动态一致性或在线退出可靠。见外置 FA35_R.lPd1pRFw/REPORT.md。其严格窗口资格也不能直接推广到倒车及微动。FA66/67 的车辆过程和横向研究依赖特定运动假设，不能替代本轮后轴静止模型。此历史证据支持谨慎处理，不能证明任意受约束过程必然失败。
