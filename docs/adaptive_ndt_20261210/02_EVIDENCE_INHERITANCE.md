# 历史证据继承矩阵

分类规则：**V**=在明确条件下验证有效；**F**=有效实验中的负结果/停止结论；**I**=证据不足；**U**=本次检索范围未找到相应机制实验。V不等于生产默认GO，F不等于整类算法无效。工程运行无效另列，不合入算法统计。

## 1. 方法—实验—结论绑定

| 研究 | 证据身份与结论 | 分类 / 本阶段处理 |
|---|---|---|
| CPU/CUDA fitness语义 | [20261003报告](</home/ltc/flyagle/analyzer/2026-10-05_ndt_localization_final_archive/analysis/fitness_semantics_20261003/REPORT.md>)；30个固定source/target/final pose，ring10对PCL最大差1.94e-5m²；592.05s旧ring3约7、PCL约23.71，搜索截断/分母影响真实存在 | V语义；不重做ring扫描，不将同量纲等同同阈值跨地图正确性 |
| fitness shell成本 | 同目录 [FITNESS_RING_OPT](</home/ltc/flyagle/analyzer/2026-10-05_ndt_localization_final_archive/analysis/fitness_semantics_20261003/FITNESS_RING_OPT.md>)；独立串行150次/组，shell6阈值分类未退化但不全局exact，系统matching尾部不随evaluator稳定下降 | V限定性能；不宣称改shell能解决错误位姿 |
| Gaussian/source-target分辨率 | [20261017结论](</home/ltc/flyagle/analyzer/lidar_ndt/audits/ndt_source_target_resolution_20261017/CONCLUSION.md>)；CUDA q50、11主帧+159连续回归；target .6在P12两帧改善，但新6条原正常代理≤1m变>2m | F稳定替代；不重新扫leaf。Source困难帧raw已删，source密度交互I |
| DIRECT7支持集合 / Gaussian统计 | [边界结论](</home/ltc/flyagle/analyzer/lidar_ndt/audits/ndt_gaussian_boundary_20261017/CONCLUSION.md>)；切格score跳变及键/μ/C交互有真实因果证据；正常帧同样有跳变；未证明查询不连续是故障主因 | V机制、I收益；平滑查询/降min_points仍非已验证方案 |
| 优化器/错误Seed盆地 | [CONVERGENCE_REPORT](</home/ltc/flyagle/analyzer/lidar_ndt/audits/ndt_convergence_basins_20261017/CONVERGENCE_REPORT.md>)；CUDA GLL/LM/导数修正11固定帧；LM11/11 INVALID_STEP；Pitch项修正终点XY11/11相同；3→1.5仅改善一困难peak，没修首错 | F当前LM/多尺度晋级；V初值/路径敏感；不能外推为CPU OMP GLL结果 |
| Score Hessian资格 | [O1](</home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_o1_observability_20261028/O1_CONCLUSION.md>)；Score导数有反例，CURVATURE_ONLY；GN/raw geometry/chart分别核对。1206冻结帧原输出保持 | V局部GN/geometry，F严格Score整体资格；不要裸逆Score H当R |
| 方向性几何 | [O2](</home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_o2_directional_20261028/O2_CONCLUSION.md>)；0105纵向弱方向稳定，loop8不普遍；conditional/Schur不同，1013错误分支可满秩 | V局部方向，I真实误差预测/融合；不新增“满秩即可信”门 |
| Native covariance | [Phase L](</home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_l_native_calibration_20261027/PHASE_L_CONCLUSION.md>)；矩阵数值有效、受控反馈成立；绝对定准与多场景标定不闭合，生产候选未通过 | V数值；I统计R。辅助RTK/生产EKF不能升级为GT |
| R→Seed→前端因果 | [Phase M](</home/ltc/flyagle/analyzer/lidar_ndt/audits/phase_m_native_feedback_20261027/PHASE_M_CONCLUSION.md>)；699共同观测×3策略、2097交叉Seed，精确复现非收敛差；Raw在0105跟随劣化是proxy机制 | V反馈机制、I绝对精度；不要把“R更几何”默认当收益 |
| Autoware结果检查 | [20261026 G2](</home/ltc/flyagle/analyzer/lidar_ndt/audits/native_covariance_20261024/phase_g2_autoware_validation_20261026/PHASE_G2_AUTOWARE_VALIDATION_REPORT.md>)；NVTL接纳713.236s首错；TP在loop8可造成40.5s候选中断；回退消息下游风险 | F生产门；V接口；另213/216迭代未知不得补造 |
| 原small_gicp点协方差 | 本地`estimate_covariances_omp/tbb`原策略，以法向/切向单位谱 `(1e-3,1,1)` 重构，不是绝对量测噪声；[FAR audit](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf-gicp15d/experiments/phase_gicp15d_pipeline/g1_covariance_ekf_seed/FAR_LIO_COVARIANCE_AUDIT.md>) | V源码；方向性约束不证明正确分支 |
| FAR FROBENIUS / SPECTRUM移植 | [FINAL_CONCLUSION](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf-gicp15d/experiments/phase_gicp15d_pipeline/g1_covariance_ekf_seed/FINAL_CONCLUSION.md>)；公式单测PASS，8可判帧FROBENIUS代理中位.373→1.691m，4帧失收敛；Spectrum真实错误Seed亦更差 | F本参数迁移；不复跑同一公式作为新候选 |
| 原GICP错误Seed退出 | [G1-R](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf-gicp15d/experiments/phase_gicp15d_pipeline/g1_recovery/G1_RECOVERY_CONCLUSION.md>)；C4_22真实历史Seed代理偏离.331m vs历史CUDA2.908m；重建target差1点、无GT；负向扰动仍可进更强inlier错误盆地 | V单帧代理退出；I连续错误Seed/绝对恢复；不宣传GICP普遍更鲁棒 |
| 旧G2闭环回放器 | [G2 summary](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf-gicp15d/experiments/phase_gicp15d_pipeline/g2_closed_loop/G2_EXECUTIVE_SUMMARY.md>)；1468帧反馈成立，但实测latency决定推进时刻，两次相同二进制后验max差.53m | V工程反馈，I精度；不复用其“20Hz足够”总判断，端到端max206.72ms |
| FAR工程框架审查 | [Phase AK](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf/experiments/phase_ak_fusion_architecture/FINAL_CONCLUSION.md>)、[G2 FAR工程审计](</media/ltc/新加卷/autoeagle/eskf_data/archive/legacy_research/ieskf_history/ieskf-gicp15d/experiments/phase_gicp15d_pipeline/g2_closed_loop/G2_FARLIO_ENGINEERING_AUDIT.md>) | V源码/合成契约；源健康、延迟、地图切换可借鉴；不是A2RL自适应阈值收益实验 |
| Phase BG native FAR实车 | [连续比较](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../phase_bg_far_lio/c1/continuous_analysis/comparison.json>)与verification；原生FAR返回4209个LiDAR结果、发布4216个cloud Header，含1个未收敛与7个缺输出Header；normal8/right3 common grid129/89，0/75/150ms仅工程参考；callback P99/max23.00/144.78ms | V真实pipeline/时序与有界参考，I绝对精度和adaptive单项收益；不把0 covariance计时解释为无uncertainty代价或20Hz签核 |
| I7 FAR融合框架 | [I7-I](</home/ltc/flyagle/eskf_localizer/research/i6_9c_loop10/i7i_far_lio/REPORT.md>)；选定ESKF IMU/速度trace缺完整NDT covariance；重复periodic submission计数不是融合量 | V接口发现，I完整原生FAR因果比较；不拿早期trace代替SIM2 |
| I10-P2 G0/G1/G2 | [FIRST_LAP_RESULTS](</home/ltc/flyagle/eskf_localizer/research/i10p2/FIRST_LAP_RESULTS.md>)；G0/G2完成，G1静止后分支/姿态重力耦合发散；G2多1014 invalid，max速度19.86m/s | F G1候选，V运行/机制，I高速>25m/s及绝对精度；G2调用固定阈值registration，不验证adaptive handler |
| I10-P3 G2 88帧 | [G2_CONVERGENCE](</home/ltc/flyagle/eskf_localizer/docs/i10p3/G2_CONVERGENCE.md>)；899相同scan，88个G2 MAX_ITER，全部G0收敛、78个G1收敛，correspondence_ratio=1 | V求解限制，I慢收敛/振荡具体原因；更多对应不等于可靠匹配 |
| I10-P5/S1 OMP以外Seed研究 | [S1-Fix完整追加结论](</home/ltc/flyagle/eskf_localizer/docs/I10P5_S1_FIX_RESULTS.md>)；初期standalone target初始化失败，后P2 ROS补测完成CUDA小扰动/有限域；22718 G0/G1/G2 −2m均可换分支 | V限定响应；不能只读报告前段“未验证”忽略后续补测，不能把CUDA结果当CPU OMP |
| 真实失败帧输入缺口 | [FRONTEND_FAILURE_INPUT](</home/ltc/flyagle/eskf_localizer/docs/i10p3/FRONTEND_FAILURE_INPUT.md>)；G1 289.188/418.646/426.314s无精确Deskew/ROI；899冻结集是别的窗、生产EKF Seed | I严格复配；保留输入缺口，不重复跑899帧声称复现G1漂移 |
| SIM-1 | [SIM1](</home/ltc/flyagle/eskf_localizer/docs/SIM1_RESULTS.md>)；ESKF+OMP XY RMSE .321m，横向P95 .274m、高速弯 .345m；A/B输入/模型合同不完全相同 | V该仿真系统收益，I单组件归因 |
| SIM-2/3/4 FAR整系统 | [SIM2](</home/ltc/flyagle/eskf_localizer/docs/SIM2_RESULTS.md>)、[SIM3](</home/ltc/flyagle/eskf_localizer/docs/SIM3_RESULTS.md>)、[SIM4](</home/ltc/flyagle/eskf_localizer/docs/SIM4_RESULTS.md>)；FAR固定PCD/update_map=false原生pipeline、独立9D EKF；姿态较好，横向尾部更差，参考RP不宜移植；约+.23m共同纵向差未定因 | V整系统观察，I adaptive独立增量；F直接RP移植；不重做参考点反拟合 |
| SIM-5/5B | [SIM5B](</home/ltc/flyagle/eskf_localizer/docs/SIM5B_RESULTS.md>)；低速优先Kistler/轴R没有稳定整体精度收益 | F默认晋级；保留Wheel低速仲裁风险，本阶段无需Loop7任务 |
| SIM-6A/B | [SIM6A](</home/ltc/flyagle/eskf_localizer/docs/SIM6A_RESULTS.md>)、[SIM6B](</home/ltc/flyagle/eskf_localizer/docs/SIM6B_RESULTS.md>)；小持续错误可过物理/NIS；5s outage maxXY2.619m；valid+3m/s速度可大幅发散；monitor不稳健 | V失效，F默认monitor；不扩状态机 |
| SIM-7 | [SIM7](</home/ltc/flyagle/eskf_localizer/docs/SIM7_RESULTS.md>)；固定观测质量拒绝与真实Seed闭环明确区分 | V机制；I用拒绝注入替代map1013故障 |
| SIM-8 | [SIM8](</home/ltc/flyagle/eskf_localizer/docs/SIM8_RESULTS.md>)；C1部分抑制有效，但抑制延迟/误拒验收不通过；C2所有闭环未激活 | F整体默认方案；I C2修正能力，不把未触发当成功 |
| SIM-8B | [RESULTS](</home/ltc/flyagle/eskf_localizer/docs/SIM8B_RESULTS.md>)、[DESIGN](</home/ltc/flyagle/eskf_localizer/docs/SIM8B_DESIGN.md>)；Oracle受控长拒绝RMSE11.318 vs接纳.353m；无扰动短拒绝baseR恢复；+.5m后稳定收敛约4.2–4.5s | V Oracle与baseR；F anchor，禁止重启C1/C2/P/R补参数 |
| SIM8B正/负例与Loop44 | [结构化R4评分](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/../SIM-8B/oracle/anchor_m2/score_r4_positive_negative.json>)；80+80两臂都78span未知+2coverage未知、0准入；Loop44 Kistler/Bosch仅1准入、无GT | F可辨识/可达性验收；Loop44仅V逻辑可达，不是正确性证据 |
| 正常SIM-0 managed机会 | [本轮只读统计](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_2026-12-10/sim0_managed_opportunity.json>)；4597帧全部F≤1.0482，跨4/10为0 | V此输入无需门控A/B；不冒称完整SIM8B普通路径回归完成 |
| KISS adaptive→NDT、LIO-EKF关联不确定性、MAD结构选择 | 当前检索到源码/历史报告，无上述单项NDT干预+GT固定输入收益实验 | U机制级迁移；可以提出最小候选，不预认有效 |

## 2. 三个“G2”不能混用

- 20261026 covariance/Autoware G2：CUDA-NDT输出检查与回退门。
- 20261118 gicp15d G2：旧自反馈驱动器及FAR工程借鉴，回放器墙钟依赖。
- 20261205 I10 G2：FAR CUDA-GICP registration适配器，固定correspondence/kernel、SVD点协方差；不包含native ThresholdHandler。

报告必须同时记录日期、backend、地图、源码commit及输入来源，不写无上下文的“G2已验证”。

## 3. 工程无效与有效失败分开

错DDS233、无use_sim_time、播放未覆盖目标窗、backend不符、库被underlay遮蔽、standalone CUDA全局target初始化超预算：均不能用于算法输赢。SIM8B R4两臂未激活是一次完成运行但判别未达覆盖的**有效失败**，不是工程回放无效，也不是算法能拒错的证据。I10 G1静止后发散则是有效运行中的候选失败。

本轮继承的是报告及已存在JSON/CSV，不重新解码原始bag。未读完所有历史每行原始日志，不宣称穷尽整个磁盘；上述主张均绑定明确报告/结构化路径，超出覆盖的机制标I/U。
