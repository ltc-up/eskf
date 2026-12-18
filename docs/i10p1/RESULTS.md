# I10-P1 交付结果（2026-12-05）

本轮完成源码审计、默认关闭的G1/G2适配、G3独立残差/迭代原型、宿主机Release构建和合成/接口回归。没有运行真实bag、真实PCD配准、ROS闭环或长时性能实验；无真实精度、收敛域改善、实时性达标或生产准入结论。

## 用户指定的仓库边界

所有新增/改动源码位于 `/home/ltc/flyagle/eskf_localizer`，基线 `6718a55`，分支`codex/i10p1-gicp-residual`。`experimental/lidar`是G1/G2配准库与G3数学模块；`experimental/lidar_ros`冻结复用现有ROS前端编排、地图、Profiler、Header Seed等实现，作为独立研究overlay（包名仍为lidar_ndt以复用接口）。不要求改变原auto-eagle运行工作区。父工作区I10增量已精确撤回，初始tracked diff SHA256=`bf739dcd298c4245413c9d1eb9e8014027a70c52db056ca301b40d62e9790e6e`，恢复后相同，porcelain状态也逐字节相同；原有未提交修改保留。

全部第三方参考源码、构建/安装/日志在 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p1_gicp_residual_2026-12-05/`；/tmp/i10p1_archive只是指向该卷的ASCII路径别名。没有复制原始bag或地图，没有把二进制加入Git。复现入口为`experimental/lidar/scripts/build_release.bash`，它只构建和合成测试。先完成SOURCE_AUDIT中固定版本准备，并对新FAR源码应用`far_lifetime.patch`。PM与TSL依赖也在本轮新归档重新Release构建，不依赖旧归档预编译库。

## 构建和检查结果

| 构建/检查 | 结果 | 范围 |
|---|---|---|
| 原ESKF Release | 5个CTest目标、107个既有GTest全通过 | 传播、Joseph、500ms历史重放、I9初始化/速度/适配等既有回归 |
| G1/G2/G3 Release CUDA配置 | CUDA Runtime预检 + 13个合成核心测试通过 | 已知刚体变换、空/少点/非有限输入、地图version/generation与指针变化、OMP/TBB、无支持/坏Header、G3有限差分/PSD/交叉P/一次提交 |
| CPU-only Release | 12个合成核心测试通过 | 无CUDA编译依赖的G1/G3；显式请求未编译FAR时报错 |
| 外部ROS前端 GICP ON | 5个CTest目标全通过，包含2个新桥接GTest | 原NDT四个回归 + Header/原子ID/固定协方差出处/不可伪造fitness与地图代际 |
| 外部ROS前端 GICP OFF | 原4个NDT CTest目标全通过 | 原CPU/CUDA测量策略、CPU目标生命周期、人工地图集合等价 |
| CUDA memcheck | 两个CUDA合成测试，ERROR SUMMARY 0、0 bytes leaked | 刚体匹配/缓存切换/重复构造销毁；不是长时间压力测试 |
| 外部overlay解析 | ESKF和lidar_ndt package prefix、消息Python类型与ldd均指向本轮install | 只查路径，不启动ROS节点 |

记录：`logs/eskf_{configure,build,test}.log`、`lidar_*`、`lidar_cpu_*`、`frontend_gicp_*`、`frontend_default_*`、`cuda_memcheck.log`、`external_overlay_verification.log`；`references/manifest.json`固定实际源码内容；`reports/eskf_unit_summary.json`记录ESKF各目标用例数。旧的ndt_gicp/ndt_default日志属于迁移前编译证据，最终验收以外部frontend_*为准。

曾遇到并保留两类失败证据：FAR上游`init(false)`把线程数设0触发TBB abort，源码补丁修复；已source旧auto-eagle underlay时CTest误加载旧liblidar_ndt.so引发新接口symbol lookup与结构ABI不匹配，CTest现显式优先build库、运行helper显式优先外部install。没有为这些工程问题调整滤波/门控。

## 对八项问题的回答

1. **历史small_gicp延迟与可复用代码**：旧G2统计P99约47ms、max117ms，不能承诺50ms预算；源KDTree/KNN协方差、每轮对应与残差、目标ROI重建和线程调度均可能贡献。原版 `aa50e354`（[I10 保留的适配器](../../experimental/lidar/ndt_test/src/gicp_registration.cpp)，[来源说明](../../experimental/lidar/ndt_test/ORIGIN.md)）已有目标/source缓存、OMP和有界TBB、刚体/有限性检查、阶段diagnostics，本轮直接复用。旧Python实验、额外谱修正和未标定位姿R不直接搬入。
2. **FAR与small_gicp区别**：G1是CPU KD最近点、KNN20、右SE3(rotation,translation)及原生LM；FAR是GPU哈希体素27邻域局部搜索、CUDA_GICP_EXT 10邻居/40点每体素、左SE3(translation,rotation)、原生CAUCHY与GN、GPU归约+CPU小矩阵解。两者SVD协方差谱有共同来源但邻域、稀疏/无协方差处理和目标不同，未宣称数学等价。FastVGICPCuda目标是Gaussian体素、多体素关联及sqrt(n)权重，另有区别。
3. **FAR移植范围**：已编译运行原生CUDA GICP、cuCollections VoxelHashMap、点normal/cov、GPU对应与归约、原生求解，并仅作接口/生命周期修复。固定目标按ROI代际一次add、GPU驻留复用，不调用update_points或插入扫描；源frame_map仍按原算法每帧更新。因此合成层面确实是固定先验目标适配。未实现完整全球GPU地图、异步ROI预取、长期CUDA压力验证或FAR整套后端。
4. **坏Seed保护与诊断**：原历史Header ESKF Seed、刚体/数值/支持检查、明确失败退出、迭代/原生目标/支持/Seed差值和原有后端原始保护；不把收敛/低目标当正确。没有新增多Seed搜索、自动重定位或全局分支认证。正常/扰动/历史漂移Seed的真实帧测试接口已保留，尚未开展。
5. **具体优化**：G1直接沿用目标下采样/点cov/KD缓存，OMP/TBB帧内并行，0额外leaf避免重复下采样，线程网格已准备。G2一次准备GPU目标、源容器预留、专用stream与CUDA Event，固定目标缓存复用；仍有上游临时分配、同步与诊断回传。未宣称最优线程数、零分配/零拷贝或20Hz合格。
6. **G3数学兼容与原型**：对15D右姿态误差，J=[nᵀ,0,-nᵀR[u]×,0,0]已有限差分核验；p/R直接受约束，v/bias经交叉P更新；固定先验坐标与Jr映射、最终P只计算一次、退化平面不产生虚假未观测信息均有合成测试。独立迭代原型已完成。没有接生产SensorEvent/DelayedReplay、没有真实点相关噪声标定。
7. **后续实测条件**：G1/G2核心、ROS编排、原子消息及外部overlay可编译，下一轮可从完整发车历史做受控接口/闭环验证；本轮未验证运行时真实点云、QoS负载或地图规模。G3只有数学/事务原型；尚需历史事件载荷、不可变地图/点云内存预算、快照receipt、路由互斥的在线实现与回归，才能回放。GNSS目前只有字段/质量/坐标/杆臂合同及一圈实验方案，未得到合格独立真值。
8. **已实现与设计边界**：详见下一表。所有未验证机制继续默认关闭，没有生产GO。

| 机制 | 当前状态 |
|---|---|
| G0 CUDA-NDT / I9 ESKF A | 数学/默认配置保留，单测回归通过；本轮不重跑Loop8 |
| G1 small_gicp OMP/TBB / 静态目标缓存 | 直接复用原版适配器的 [I10 副本](../../experimental/lidar/ndt_test/src/gicp_registration.cpp)，合成/编译/桥接验证 |
| G2 FAR CUDA固定ROI / 原子输出 | 移植并合成验证，未真实地图验证 |
| G3平面查询/残差/J/信息/MAP迭代/版本化去重与路由receipt | 独立原型已验证，默认没有在线调用路径 |
| G3在线历史事件/DelayedReplay点云载荷 | 设计完成，未实现 |
| 异步ROI/全局显存驻留/上游每帧分配深度优化 | 未实现，不能报性能收益 |
| 粗到细/异常局部恢复/多初值 | 不启用，没有新搜索实现 |
| GNSS起点共用校准/Frenet首圈评价 | 字段、质量和坐标接口方案，未实现提取标定/本轮未运行 |
| 端到端队列/时延P95/P99及Deskew GPU竞争 | 诊断接口保留，真实负载未验证 |

## 下一步运行边界

运行仍可复用原auto-eagle的传感器、Deskew及启动编排；先source外部overlay helper，核对`ros2 pkg prefix eskf_localizer`与前端包路径，ESKF用外部包，不能同时启动两份ESKF或两份前端。合并后的G1/G2完整Loop8 YAML已准备为`configs/g{1,2}_loop8_prepared_not_run.yaml`，仅用于后续审阅；以ROS参数`config_file`给外部前端，不改父配置。GNSS只离线参考；统一发车初始化，经Pit完整历史进入同一第一圈，Pit不计精度指标。现阶段不凭本轮合成测试或已有A数据宣称新前端提高精度、改善真实收敛域或满足20Hz/100Hz。
