# I7-F：15D 分步融合与车辆输入机制隔离验证

日期：2026-11-29。基线为外部 ESKF `cb58da7`。**正式 15D 滤波、DelayedReplay、NDT Seed、Deskew、Observer、参数和输出路由均未修改。** 本轮没有启动九宫格或运行完整 Loop10/Loop44。本文的 C++ 候选是研究目录内独立可执行文件；其结果不能作为生产闭环验收。

## 1. 候选实现与数学契约

[fusion_candidates.hpp](fusion_candidates.hpp)、[fusion_candidates.cpp](fusion_candidates.cpp)复用当前 [15D 传播](../../../src/kalman_filter/imu_propagation.cpp)、[SO(3) 注入/重置](../../../src/kalman_filter/eskf_state.cpp)、[Joseph 更新](../../../src/kalman_filter/eskf_filter.cpp)、[LiDAR 杆臂观测](../../../src/measurements/lidar_pose.cpp)、Wheel 和 Kistler 观测。A 为未修改的 [DelayedReplay](../../../src/delayed_replay.cpp)，E/F 没有链接到 `eskf_core`。测试保留 `p,v,R,bg,ba`、原始 Header、固定 LiDAR R、物理门控与 NIS 门控；一条物理观测只在分份前门控一次，随后每份采用 `5R`，不把迟到观测改写到当前时刻。

- **E，完整克隆。** 每个保留的真实 Header 有一个 15D 名义状态，`P` 覆盖所有克隆间交叉块。IMU 预测用 `P_{new,j}=F P_{last,j}` 和 `P_{new,new}=F P_{last,last}Fᵀ+GQGᵀ`。旧时刻的份额以 `K=P_{*,τ}Hᵀ(HP_{ττ}Hᵀ+5R)⁻¹` 同时修正全部克隆；对完整联合矩阵做 Joseph 更新，并对**每个**克隆的姿态误差注入执行对应 reset Jacobian。完整联合矩阵通常仅半正定，因为新克隆的离散过程噪声只有 12 个通道；要求整矩阵严格正定是错误的，测试改为检查全矩阵半正定及当前 15D 边际严格正定。裁剪做边际化，待完成因素引用的旧克隆不能删除。
- **F，原 Header 确定性重传播。** 物理 ID、原始 Header、原始观测、五份总数与已释放份数存入因素日志。每释放一份，就从已提交检查点按 Header 重算传播、份额、交错 Wheel/Kistler 更新及后续历史；份额始终插入同一个旧 Header。只有重算全部成功才交换历史与份额进度；失败时保留旧检查点。裁剪只在被删历史不再有待完成因素时执行。

两种候选都拒绝重复 LiDAR Header/物理 ID、无效或超出历史观测。门控是各候选在收到物理观测时对该 Header 的先验边际各执行一次；本序列 11/11 接纳一致，**复杂交错历史中候选门控仍可能分歧**。E 的历史查询是受后来观测条件化的旧克隆，F 查询是重放到该 Header 的后验；两者不能未经定义就替换生产 `DelayedReplay::at()`。这套隔离实现覆盖本轮规定的 LiDAR、IMU、Wheel、Kistler 路径与保护机制，尚未包括 GNSS、任意多源切换或生产事件队列，因此仍需独立集成设计。

## 2. 15D 正确性、平滑与恢复

[test_candidates.cpp](test_candidates.cpp)用同一个 15D 初值、真实 10 ms Header、非零过程噪声、杆臂与偏置，安排直线、两段转弯、加减速、11 条 60 ms 迟到 LiDAR、交错 Wheel/Kistler `vy`、峰值三条同时未完成的五份观测。A 每条一次，E/F 每条五份。测试覆盖重复 Header、物理拒绝、待完成因素阻止裁剪、完成后裁剪、无效份额重算失败回滚、完整联合 `P` 半正定及历史查询。[原始指标](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d.json>)、[分段分析](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d_analysis.json>)、[物理观测 NIS](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d_gates.csv>)、[修正 CSV](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d_corrections.csv>)、[图](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d_comparison.png>)。

| 结果 | A | E | F |
|---|---:|---:|---:|
| LiDAR 物理观测接纳 | 11/11 | 11/11 | 11/11 |
| 稳定段横向步长**相对合成真值的误差** P95 | 0.939 mm | 0.692 mm | 0.692 mm |
| 稳定段一次提交的横向修正绝对值 P95 | 3.672 mm | 0.766 mm/份 | 0.766 mm/份 |
| 稳定段位置差分/速度不一致 P95 | 0.362 m/s | 0.158 m/s | 0.158 m/s |
| 稳定段横向位置误差 P95 | 23.25 mm | 23.26 mm | 23.24 mm |

E/F 末态五组名义状态中最大差 `1.74×10⁻⁴`，15D `P` 最大元素差 `4.73×10⁻⁵`；E 与 A 末态最大差 `1.18×10⁻⁴`。E 完整联合 `P` 最小特征值约 `−8.7×10⁻¹⁶`，在数值零附近。差异来自 E 在受后续观测条件化的历史克隆处再次线性化、F 每次从旧 Header 顺序重算，并在每次 SO(3) 注入后改变线性化点；**不应要求非线性逐字节相同**。保留的 1.20 s 历史查询 E/F 最大状态差 2.31 mm，也反映上述查询语义差别。四项失败/回滚检查和待完成裁剪拒绝通过。

合成序列前 0.3 s 的初始误差修正有超过 0.2 m 的跳变，分份并没有消除所需总修正，只延后了它；上表平滑指标仅取 0.30–1.30 s。该压力序列真值的车体系 `|vy|` P95 达 **4.24 m/s**，高于下面真实输入的观测范围，故不能把其绝对平滑数值外推到赛车。

另用同一序列给一条仍能通过当前门控的 LiDAR 位姿增加 **0.8 m 横向错误**，与无错误版本比较，[结果](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/wrong_match_comparison.json>)：该条原始 NIS 在 A/E/F 约为 `2.18/2.18/2.18`，低于既有 6D 门限 `22.46`。A 在接收时偏离 0.134 m，E/F 首份偏离约 0.031 m，但末份后均约 0.134 m；最大偏差均约 0.135 m。稳定回到相对正确分支偏差 `<0.1 m` 的时刻 A 为 tick 74，E/F 为 tick 78，且到 tick 130 三者仍约 0.067 m。五份只是分散错误注入，并未改善错误匹配恢复，反而让完整响应与恢复推迟。物理门控外的 0.25 rad 错误姿态被三候选拒绝；这并不覆盖所有错误匹配类型。

**时间语义：** 这组观测 Header 比首次处理前沿旧 60 ms，五份在接收后 0/10/20/30/40 ms 释放，末份距原 Header 100 ms。60 ms 是观测年龄；40 ms 是分步修正滞后；下节的计算耗时是第三种量。隔离程序没有 ROS 发布，不能测实际输出状态年龄、通信延迟或 NDT Seed 闭环效果。

## 3. Release 计算及分配成本

独立 CMake 用 `-DCMAKE_BUILD_TYPE=Release`，GCC 13.3、Eigen3；130 个 10 ms tick、11 条五份 LiDAR、交错速度观测。下表为同机三次独立重复的中位数，括号给三次范围；仍需按真实事件密度验证。[逐次计时](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/benchmark_repeats.json>)、[原始状态指标](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/deterministic_15d.json>)、[Massif 记录](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/massif.out>)、[Massif 摘要](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/massif_summary.txt>)。

| 路径 | 测量 |
|---|---:|
| A 的全部 `ingest` 总耗时 | 1.49 ms（1.43–1.69）/ 1.3 s 序列 |
| E 联合更新总耗时 | 3.35 s（3.34–3.37）/ 1.3 s 序列 |
| E 单次联合更新 P95 / Max | 43.28 / 58.91 ms，中位数 |
| E 保留联合 `P` 峰值 | 3.03 MB；Massif 全进程瞬时堆峰值约 19.8 MB，主要是联合矩阵临时副本 |
| F 份额重放总耗时 | 10.21 ms（10.05–10.47），累计重算 3067 个事件 |
| F 单次重放 P95 / Max | 0.246 / 0.276 ms，中位数 |
| F 保留与重建快照内存 | 约 139 KiB；不含容器容量和分配器开销 |

E 是**数学完整、密集矩阵直接实现**，其成本不能据此断言任何优化后的完整克隆都无法实时；但这个版本明显不能进入 100 Hz 路径。F 在本合成负载下有较大的 10 ms 周期余量，不过真实 I7-B LiDAR 重放后缀 P95 约 30 事件，候选多份可能放大高峰；当前约 0.23 ms 不能替代实测 P99、队列等待和内存分配。Massif 的全进程峰值包含 E、F、A 和 Eigen 临时矩阵，不是 E 独占 RSS；本轮没有可靠的每候选分配次数统计。两者均未做工程优化，选择不能只按这一组微基准。

## 4. 车辆模型与输入链：源码和实测

原生产 [6D 车辆预测](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_localizer/src/state_transition.cpp:27)使用 `p_dot=vx[cos(yaw+b),sin(yaw+b)]`，没有独立 `vy`。其 [Converter 速度滤波](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/ekf_converter/include/velocity_sensor_filter.hpp:11)为每轴三状态 `velocity, rate, acceleration` 的预测/更新，先处理 Kistler 原始速度，再按状态和车速选择 Kistler/Wheel `vx`；原 EKF 本体融合 Twist 的 `vx,wz`。当前 ESKF [IMU 输入管理](/home/ltc/flyagle/auto-eagle/src/a2rl_localization/eskf_localizer/src/manager/imu_input_manager.cpp:20)保留可选因果 FIR，正式配置 `bosch_fir/vectornav_fir=[1.0]`，Wheel `vx` 与 Kistler `vy` 是独立测量；15D 惯性传播允许真实侧向速度、姿态误差、重力和零偏耦合影响横向位置。

FAR-LIO [IMUHandler](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/imu_handler.hpp:76)处理多源有效性/加权、FIR、偏置及 2D 倾斜补偿；[VehicleModelHandler](/home/ltc/flyagle/3rd_party/FAR-LIO/lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/vehicle_model_handler.hpp:56)在 NonHolonomic 中用轮速给 `vx` 并令 `vy=vz=0`，在 SingleTrack 中由转角求侧偏角产生 `vy`，Kinematic 不强加该轮速模型。仓库 [组件注册](/home/ltc/flyagle/3rd_party/FAR-LIO/ros_packages/tam_state_estimation_node/components/state_estimation_node.cpp:24)包含不同 2D/3D 组合，不能把它们合称同一配置；[示例配置](/home/ltc/flyagle/3rd_party/FAR-LIO/config/far-lio.yml:66)的五抽头 IMU FIR 伴随平均输入延迟、状态机、协方差自适应和异常保护。[I7-D](../i7d/I7D_FUSION_LAYER_STUDY.md)已定位 DelayCompensation、周期缓存观测、协方差膨胀及残差裁剪。本轮没有把它们当作互相独立的“平滑开关”。

[input_audit.py](input_audit.py)只 seek 原 Loop10 bag 的 920–945 s 和 1120–1145 s，[结果](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/input_audit.json>)：Kistler `/sensor/kistler/twist` 在传感器坐标系的 `|vy|` P95 分别为 **0.34/0.30 m/s**，约为 `vx` 的 **2.24%/2.00%**；这些数值未重建 status、外参和车体系角速度杆臂，故只能说明横向输入并非普遍为零。Bosch Header 中位间隔约 5.01 ms；对记录的 `ωz` 直接做示意性五点均值，首差标准差仅从 `0.000507→0.000467`、`0.000357→0.000324 rad/s`，其中也包含真实运动，不能把下降全称为噪声滤除。该 FIR 的物理群延迟约 **10 ms**，原 Header 不应改写。

[motion_ablation.cpp](motion_ablation.cpp)另构造**相同**的 200 Hz 15D 真值、LiDAR、Wheel 与 Kistler 输入，真值车体系 `|vy|` P95 约 0.257 m/s；四组只改变 IMU 是否加已知高频扰动、是否用示意性五抽头因果均值、是否融合 Kistler `vy`。固定原生产 15D Q/R、观测门控和 60 ms LiDAR 延迟，不调参数。评价区间为 1–3 s；结果是合成机制消融，不是原 Loop10 的精确三维复现。[数据](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/motion_ablation.json>)、[CSV](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/motion_ablation.csv>)、[图](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/motion_ablation.png>)。

| 模式 | 横向步长误差 P95 | 横向位置误差 P95 | 速度误差 P95 | 偏航误差 P95 | LiDAR 接纳 |
|---|---:|---:|---:|---:|---:|
| 原始 IMU + Wheel vx + Kistler vy | 0.698 mm | 4.54 mm | 0.00359 m/s | 0.000090 rad | 59/59 |
| 五点因果 FIR + 同样速度源 | 0.798 mm | 5.39 mm | 0.0258 m/s | 0.00175 rad | 59/59 |
| 原始 IMU + Wheel vx，**无 vy** | 2.907 mm | 11.18 mm | 0.0192 m/s | 0.000087 rad | 59/59 |
| 理想无扰动 IMU + 同样速度源 | 0.699 mm | 4.56 mm | 0.00356 m/s | 0.000092 rad | 59/59 |

去掉真实 `vy` 在该控制序列显著损害横向一致性。LiDAR 横向投影的先验 `HPHᵀ/R` P95 从约 **0.310 升到 0.474**，实际横向增益投影 P95 从约 **0.237 升到 0.321**；同一类 LiDAR 更新对当前横向位置的修正 P95 从 **1.66 升到 5.46 mm**。这说明仅比较两套 R 数字会遗漏 P、速度约束和创新的联动，也不能把较小步长归功于强行 `vy=0`。本合成序列中 Wheel 的横向位置修正 P95 约 0.004 mm，Kistler `vy` 约 0.44 mm；LiDAR 的 1.66 mm 更大，IMU 传播与姿态耦合还参与其间，不能把这些单次修正量直接加为总误差。示意 FIR 虽压制注入的高频分量，却给正常角速度/加速度加约 10 ms 相位延迟；在这条序列中没有净收益。理想 IMU 与原始 IMU 结果接近，说明本序列的**所选**高频扰动不是剩余误差主因；它不量化真实 Bosch 的全频噪声或实车偏置。旧 EKF 的 Converter 速度滤波、6D 横向约束、观测维度/权重、Q/R 和统一发布仍相互混杂；没有同输入的完整 15D 因果载荷及独立真值，**不能宣称已量化真实 7–8 倍平滑性差距的主因**。

## 5. 技术决定与下一验证门槛

**保持生产 A 和现有 Kistler `vy` 融合，不启用 E、F、五点 FIR 或硬零侧速。** 本轮 E/F 的 15D 数学路径可运行且合成稳定段平滑指标改善，F 在此负载下比未经优化的完整 E 更接近实时要求；然而五份会使正确与错误的有效 LiDAR 修正都晚约 40 ms，且错误分支恢复没有改善。现阶段不选择组合方案，也不修改核心运动模型。若未来继续融合层方案，以 F 为隔离真实短窗口的优先验证对象，同时保留 E 作为联合协方差数学参照；仅当短窗口证明弯道横向误差、正确 LiDAR 接纳、错误分支恢复、NDT Seed 和 Replay P99 均合格，才讨论生产接入。C20/C50 与原 EKF 只作为历史参考，不扩展 OutputPredictor。

下一阶段需采集完整 IMU、外参、Wheel/Kistler、LiDAR 位姿及因果提交顺序和初始 15D 状态/协方差，固定 NDT 输入作短窗口 A/E/F 对照，再检验实际输出年龄、首末份前沿、NIS 与每来源状态增益、P 一致性、内存分配/队列等待、弯道横向独立参考误差、失败回滚及错误匹配恢复。若再做真实闭环，须保持 A 驱动 Seed、Deskew、Observer，候选不反馈。真实数据不完整时不得用旧 EKF 或合成真值冒充真实定位精度；完整 Loop10/Loop44 与实车验收不在本阶段。

## 6. 复现

```bash
RUN=$(mktemp -d "/media/ltc/新加卷/autoeagle/eskf_data/experiments/i7-recheck-XXXXXX")
cmake -S research/i6_9c_loop10/i7f -B /tmp/i7f_release -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/i7f_release -j2
/tmp/i7f_release/i7f_candidates "$RUN/deterministic_15d"
/tmp/i7f_release/i7f_candidates "$RUN/wrong_match_15d" --wrong-match
/tmp/i7f_release/i7f_motion "$RUN/motion_ablation"
python3 -B research/i6_9c_loop10/i7f/analyze_candidates.py "$RUN/deterministic_15d"
python3 -B research/i6_9c_loop10/i7f/compare_wrong_match.py --input-dir "$RUN" --out "$RUN/wrong_match_comparison.json"
python3 -B research/i6_9c_loop10/i7f/plot_motion.py --input-dir "$RUN" --out "$RUN/motion_ablation.png"
python3 -B research/i6_9c_loop10/i7f/input_audit.py --out "$RUN/input_audit.json"
```

包级 Release 构建通过；现有 `test_core` 26 项、`test_adapters` 10 项通过，Colcon 总计 38 项、0 失败。所有大体积源 bag 与地图留在原目录，派生短窗统计、图和内存剖析已归入[历史结果](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/i7f/>)。
