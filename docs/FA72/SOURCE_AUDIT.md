# 源码与记录审计

基线 bb620b5 仅增加 FA71 文档，滤波源等同 10d62eb。工作区清洁，生产仓保留既有修改。使用 FA71 的实际 overlay、消息版本及独立命名空间，逐包 YAML 的外参不混用。构建与前缀核验见 REPRO.md。

- `src/kalman_filter/imu_propagation.cpp:51–104` 输出离散 F/G/Q，状态在 IMU 原点。
- `src/kalman_filter/eskf_filter.cpp:40–100` 使用实际创新、增益、Joseph、右扰动 reset。
- `src/estimation/delayed_replay.cpp:149–154,1080–1235` 按 Header、类型优先级、事件 ID 排序，恢复快照并重演后缀，拒绝或中止时不提交。历史修订只影响此后可用状态，已经发布的消息不会改写。
- FA71 `*_eskf.bin` 含事务提交/中止、事件身份、传播及更新的实际矩阵和状态。原记录仅覆盖指定窗口，发布预测等调用可能有零事件身份。分析只采用已提交事务的事件步骤。物理历史与事务先后分别处理。
- FA71 的 Raw/D 序列包含实际 Header 及接收时间。矩阵事件时间不等于接收墙钟。匹配时同时核对同 Header 的状态，无法匹配的样本单列，不用最近邻掩盖时差。
- FA70 B27 使用生产真实平面滤波和延迟互协方差，27 槽仅作容量对照。其历史状态不可由 ESKF 的 P 替代。未获得生产每一窗口完整平滑入口的联合账本，因此不报告虚构的 B27 M/C 分解。

FA58 的实际克隆短窗与本轮方法见 FA58_COMPARISON.md。

## 本轮新增的可复核入口

- `src/ros/eskf_node.cpp:720–755` 在正式输出条件满足时调用 `publishEstimate`。隔离副本在调用前记录发布槽的状态与 P，并关联最后成功提交的事务 ID。实际发出的 Raw 另与归档逐 Header 对齐核验。
- `src/ros/node_configuration.cpp:250–257` 取 `imu_bosch` 外参平移作为 `imu_in_base_`。各包读取各自 FA71 生效 YAML，Loop44 杆臂数值核验见 `NUMERICAL_CHECKS.json`。
- `src/kalman_filter/imu_propagation.cpp:51–103` 对 IMU 原点以中点姿态投影比力并积分位置、速度。F 包含速度、姿态、两类 bias 的耦合，G/Q 包含白噪声和 bias 随机游走。
- `include/eskf_localizer/measurements/low_speed.hpp:92–106` 的软 NHC 观测为后轴车体系横速，R 为标准差平方。生效 YAML 采用独立门控，标准差 0.175 m/s。NHC 不提供绝对位置，位置注入经交叉协方差发生。
- `src/measurements/lidar_pose.cpp:67–120` 的位置残差对应后轴，姿态残差采用原始 6D 模型。`src/kalman_filter/eskf_filter.cpp:40–100` 实施 NIS、Joseph 和姿态 reset。
- `src/measurements/optical_velocity.cpp:20–48` 使用传感器杆臂与角速率，按轴建立残差。Wheel、Kistler、NHC 的实际事件身份与接受结果来自原生记录。
- `src/measurements/stationary_constraint.cpp:9–51,53–105` 的既有静止传播、惯性约束、ZUPT 与本轮被动诊断不同。本轮有效配置关闭 stationary。历史 `propagateRear` 研究逻辑位于 `imu_propagation.cpp:178–220`，本轮未启用。
- `src/estimation/delayed_replay.cpp` 的快照重演与原生插桩提交标记关联。两次运行账本分别以实际发布事务与最终物理历史为准。数据行缺失或无法匹配时不插补发布分解。

本轮唯一源码差异在外置生成的 `node_publish.cpp`、`replay_publish.cpp`、`trace.hpp`，由 `prepare_publish.py` 可重建。研究仓滤波源及生产仓均未修改。运行使用各包 FA71 YAML、ROS Jazzy 消息 overlay 和 FA71 编译模型。发布标记插桩的逐样本等价结果见 `PUBLICATION_REPLAY_EQUALITY.json`。
