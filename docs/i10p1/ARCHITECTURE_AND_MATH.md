# I10-P1 架构、数学与接口

```mermaid
flowchart LR
  Cloud[Deskew基线输出 base_link 原始Header] --> Node[现有组件队列与过滤]
  Seed[I9 Header时刻历史Seed] --> Node
  LMM[LocalMapManager不可变快照] --> Node
  Node --> G0[原CUDA-NDT]
  Node --> G1[ndt_test原生small_gicp]
  Node --> G2[FAR CUDA-GICP固定先验ROI]
  G0 --> Atomic[LidarMatch唯一观测ID]
  G1 --> Atomic
  G2 --> Atomic
  Atomic --> I9[I9位姿观测管理与DelayedReplay]
  G3[G3默认关闭残差/迭代库] -.独立事务原型.-> Prior[Header历史先验与只提交一次]
```

`experimental/lidar`是可独立构建的C++库，不另起一套ROS节点。`lidar_ndt/ExperimentalRegistration`只是编排桥；G1直接调用复用GicpRegistration，G2适配Eigen/CUDA接口。G0默认路径、原topic、初始化、传播、Q/R、100Hz输出和速度机制不改变；BUILD_GICP_EXPERIMENTS默认OFF，显式请求不可用后端会报错，不静默无观测。GICP默认开关及配置均独立。

## 坐标、时间和地图契约

现有Deskew输出已经在base_link。现有NDTProcess仍负责PCD-map与ENU map转换，仅转换一次；统一前端输出T_PCDmap_base，再由已有transform_PCMtoN转换成map→base，不能在GICP重复施加LiDAR杆臂。`RegistrationInput.sensor_stamp_ns/sensor_frame_id/frame_id`记录原始Header/物理ID；组件原子消息保留pose Header及同一ID。Seed方向是target<-source。失败位姿维持现有哨兵策略，matcher_valid=false；G1/G2原始协方差只作未标定出处，消息里的0.25m²/1°是实验性固定provenance，后端配置明确使用固定R，不把Fitness、点协方差或H逆当作R。

目标所有权为共享不可变点云，缓存键pointer+map_version+ROI generation；G1沿用ndt_test的完整区域比较。G2额外的Eigen转换仅在目标变化时发生，源转换复用容量，CUDA目标只add一次；prepare成功后切换，失败不发布半成品。默认复用现有LocalMapManager ROI，未实现异步ROI准备或全局GPU驻留优化，也未加载真实map测显存。固定map_1224后续只引用原路径，不复制。全局驻留是否值得做，要先测体素占用/点上限/显存；本轮选择可控ROI路线。

G1沿用已有OMP/TBB实现，单帧串行，帧内并行；配置保留1/2/4/6/8/12线程实验，TBB arena有界。没有启用多帧并行配准、额外多初值搜索、Hessian退化权重或回收生产EKF/GNSS Seed。坏Seed可仍收敛错误分支，现有原始5m/5°/参考门控保护并不能证明正确。输出迭代次数、终止原因、对应支持、原始objective与Seed变化，可供后续固定帧正常/人工扰动/历史漂移Seed的收敛域实验；本轮不运行那些真实帧实验。

G2保留原始GN/CAUCHY/SVD/邻域策略，源frame_map自行算协方差。`gpu_elapsed_ms`由同一非默认stream上的CUDA Event测register_frame包围区间，`synchronize_ms`显式等待，`total_ms`主机端到端包括回传；Event区间因内部host求解/同步有气泡，不等于纯kernel累计。PCL->Eigen->FAR源格式仍有host转换，upstream内部分配尚未消除，不声称zero-copy。G2 `correspondences`及objective是最终pose对原输入源的诊断查询数量/欧式平方和，不是经过frame_map稀疏化后的原生优化inlier数/CAUCHY代价。原生H未公开因此NaN，不伪造GICP位姿协方差。G1 H是原生最后线性化的右SE3(rotation,translation)值；FAR左SE3(translation,rotation)不同，禁止直接互换。

## G3数学模型

当前误差顺序 `[dp,dv,dtheta,dbg,dba]`，p/R为IMU原点在map的位置和姿态，R右扰动。固定外参T_IL将输入点q转到IMU：u=R_IL q+t_IL。若输入已经是Deskew的base点，则应提供base→IMU固定外参；若上游已转至IMU则外参Identity；不再Deskew，不将base点当原始LiDAR点重复变换。

平面用单位n和d，h=nᵀ(p+Ru)+d，观测为0。线性化J=[nᵀ,0,-nᵀR[u]×,0,0]；速度和bias没有直接列，但15D交叉P产生间接约束。残差正号h与gradient b=Jᵀh/variance一致，修正求负梯度。线性化有限差分覆盖非零杆臂/姿态，不靠identity特例。

`fitPlane`检验邻居>=5、有限性、次小特征值非零（拒绝共线）、最小/次小特征值比例及最大点面距离；`PlaneMap`复用固定KDTree查询，拒绝支持不足/距离过远/残差过大，`Information`累积15x15 H、15x1 b和cost，不构造m×m R。单点有效variance只作为实验有效噪声；共享Deskew/地图的点相关性没有标定，不能把海量独立点假设当真实统计模型。

迭代以δ为相对原始先验的固定坐标：p=p0+δp、R=R0 Exp(δtheta)。B=diag(I,I,Jr(δtheta),I,I)把固定坐标增量变为当前右切空间。每次solve使用同一个P0：

`A = P0^-1 + Bᵀ H(current) B`

`step = A^-1 (-P0^-1 δ - Bᵀ b(current))`。

只有收敛后重新线性化一次，`Ppost = B (P0^-1+BᵀHfinal B)^-1 Bᵀ`，运输到最终当前右切空间。没有每次迭代把后验P当新先验，也没有通过截断实际修正但维持小R收缩P。纯平面未观测的XY/yaw在无交叉先验时不增加信息；交叉先验引入的间接收缩是合法条件化。没有移植FAST-LIO重力S2/可估计外参/SLAM建图。

## 延迟与一次提交边界

G3目前是独立实验原型，**没有接入生产SensorEvent/DelayedReplay分支**。`ScanTransaction`携带原Header、ID、prior_revision，提交校验状态时间/修订版本、consumed及`ScanFusionReceipt`；receipt记录选中Pose/PointPlane路由与上一物理观测ID/时间，同帧、乱序直接提交和Pose路由被拒绝。调用者必须串行并把revision、receipt与历史先验一同快照；迟到事件应恢复对应旧快照后按确定顺序重新build/iterate，再只提交一次。不能从当前外部地图/当前prior重放历史。

后续要新增残差事件时，事件持有不可变源点云、固定地图generation shared_ptr、外参与噪声策略版本；每次历史后缀重算恢复receipt并重新建立依赖prior的对应点和迭代。匹配器原始Header/后端元数据是固定事件属性，历史创新/对应点是重算属性。禁止同时融合GICP/NDT位姿与G3同一帧信息。500ms历史保留可能使点云共享所有权占用较大，必须先测内存预算。当前事务测试证明数学与提交原型边界，不代表在线延迟残差融合已完成。

## 性能记录

现有异步bounded Profiler增加source_tree/cov、target_build/tree/cov、optimization、H2D、GPU Event、sync、correspondences/ratio/cache_hit/raw_score_kind列，缺失NaN，原列保留。G0这些额外实验字段默认NaN/unknown；无新增周期观测。原始队列/状态年龄/最终Header修正沿I9诊断。G3现有search_and_fit计时与Information统计；细分逐点搜索/拟合/ESKF/Replay墙钟尚未接入在线记录。不以本轮合成耗时宣称20Hz/100Hz或P99达标。


部署修订（用户确认）：所有I10实现、ROS编排与构建入口位于外部`eskf_localizer/experimental`。`experimental/lidar_ros`是原组件源码的冻结研究overlay（仍叫lidar_ndt，接口保持兼容）；原auto-eagle不新增包、不修改源码/配置。`reports/parent_restored_verified.txt`证实父工作区tracked diff和status与I10开始前逐字节一致。运行用原underlay加本轮外部ESKF/前端overlay，路径检查见source_overlay.bash。
