# FA9：先验地图几何一致性与定位精度上限验证

日期：2026-12-16。FA9基于本研究工作树 `3899af4`，未修改生产算法、默认配置、原始MCAP或原始地图。完整地图、source、逐帧NDT轨迹和散列保存在外置目录 [`phase_fa9_map_consistency_2026-12-16`](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/REPORT.md>)。

## 结果

- **Map-A来源：** 输入归档的SIM-0 metadata把 `yas_north_0911.pcd` 标为 `simulator_map_pcd`，文件SHA-256与SIM-1记录一致；没有找到足以确认FAST-LIO2+PGO建图来源的建图日志或独立溯源证据。
- **坐标和输入：** 按已审计SIM-1契约，GT CSV已经是map/base_link，不重复应用NED变换或杆臂。三路LiDAR使用核实的仿真外参变换；原始PointCloud2无可靠逐点时间，不合成deskew。
- **静止首帧同输入反事实：** 对Header 6.18524s同一Source及归档Seed，Map-A的NDT重放与记录Match位置一致，XY误差约37.57cm；非测试静止段7–10s构建、0.8m PCL降采样的Map-B收敛到约2.10cm XY误差。横向绝对误差约18.96cm降到0.32cm。此首帧Map-B由不同扫描时间构建，测试扫描未进图。
- **静止连续段：** 15帧Map-A/Map-B均15/15有支持且收敛，XY误差P50约37.57cm/1.50cm，横向绝对误差P50约19.70cm/0.37cm。该15帧使用同Header GT作离线初值，因此只是盆地和地图反事实诊断；不按在线精度结果晋级。
- **预选动态哨兵：** 静止、85.8s直道、107s、118.6s、145.3s及197.7s共12次配准全部有支持并收敛。118.6s与197.7s是同一物理弯道的两次经过。
- **独立留出扫描圈：** 从不含验证扫描的相邻前一圈 `[237.3,316.4)` 构建Map-B，对 `[316.4,395.5)` 785帧做相同输入原生NDT配对。两图均785/785有支持并收敛。XY误差P50/P95约为Map-A `0.239/0.568m`、Map-B `0.074/0.189m`；逐帧横向绝对误差改善中位约6.30cm，XY改善中位约17.56cm。50m物理弧长箱等权横向改善中位约5.46cm，56箱中47箱改善、9箱恶化。相邻帧不视为独立样本；此结果是一圈条件反事实，不代表多圈泛化。

## 资格与解释

初版Map-B误用了世界原点floor体素，而Map-A使用PCL `VoxelGrid`。该版所有Map-A/B精度统计都标为 `INVALID_VOXEL_PHASE_CONFOUNDED`，不作为结论。修正版从原始Map-B重建，同原始Map-A通过同一个PCL 0.8m处理；Map-A全图和ROI逐字节散列与旧PCL产物相同。PCL根据各输入自己的边界产生网格相位，未人为强制同一格点原点。

预注册的后圈建图 `[395.5,472)` 经GT轨迹空间覆盖审查发现未覆盖留出路线，因此在候选配准误差检查前作废；改用 `[237.3,316.4)` 相邻路线遍历。Map-B动态图由91,598,075个原始传感器点检查、84,119,191个点进入空间ROI、PCL降采样为668,411点。Map-A相同处理后为1,214,611点。

Map-B是同一仿真运行内以GT/TF累积的非测试扫描图，不是独立物理真值。它与验证数据共享仿真器、GT、外参及潜在扫描畸变。实验说明固定Source和Seed时地图目标能导致显著的定位误差变化，支持“当前Map-A/观测几何一致性是重要误差来源”；无法单独判断误差由Map-A建图、地图坐标、仿真输入或共同GT契约哪一项造成。整段Map-A NDT重放有一个超过10cm的偏差点，虽余下控制重放紧密复现，故整段是研究overlay对照而非逐帧精确生产复现。动态连续验证的Seed取每个Match Header最近的归档`/localization/eskf/seed_odom`，Map-A/B两臂共用该Seed，但无法证明它就是生产前端实际消费的原子Seed；因此精确在线Seed复现资格为证据不足。完整留出路线的结构化probe未记录逐帧耗时，本轮不作实时性结论。

FA8-R同步回调审计确认 `state_stamp_s0` 是shadow Estimate Header。MD+LiDAR初始化后1,982条同步记录中67条native/shadow Estimate Header不同，差异绝对值P50/P95/max为0/0/10ms。按同步记录分别用各自Estimate Header插值，M-D+LiDAR横向改善中位约−1.60cm，旧单独state trace为−1.35cm；中位差约−0.25cm，但逐horizon差异P95约8.41cm。未重放205秒数据。历史无LiDAR汇总中的异常大误差不用于判断。

## 决策

Map-B反事实足以证明Map-A地图/点云几何契约可构成主要定位瓶颈，值得继续做地图来源、时空契约和独立几何参考审计；尚不满足替换生产地图的证据条件。FAR-LIO Map-C因缺少可靠逐点时间且输入契约未资格化而 `NOT_RUN`；静态场景Map-D因无独立可用几何数据 `NOT_RUN`。下一步应取得不使用测试圈GT的独立静态地图/建图链并在新的物理路段重复验证。暂不开展新匹配目标、CUDA或ESKF修改。

复现脚本位于 `research/adaptive_ndt_20261210/fa9/`。自动资格与具体帧统计由外置 `gate_results.json` 生成；无效及边界结果见 `negative_results.md`。
