# FA12-R2: SIM-1 时间契约与短窗资格结果

## 范围

本次仅使用 SIM-1 仿真输入和配置。没有加载实车 MCAP、实车融合组件、实车外参或实车 ESKF/NDT 参数。实车版 `lidar_fusion_undistorition_v1` 的静态变换分支仍会在未执行运动补偿时把 Header 加 50 ms；这是独立的源码审计事实，本次 SIM-1 回放没有使用该组件。

外置归档：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r2_timestamp_baseline_2026-12-17/`。

## 运行配置核验

运行前按当前 `AGENTS.md` 逐项检查了 bag、融合组件、外参、去畸变、NDT、ESKF、QoS、时钟、地图和短窗：

- 输入为 `phase_fa12_mapb_closed_loop_2026-12-16/closed_loop/closed_loop_input`，由 SIM-1 仿真 MCAP 确定；原始 MCAP 未修改。
- 融合包解析到 `SIM-1/install_fusion/lidar_fusion_undistorition`，配置为瞬时点云、无去畸变，三雷达采用已核实 SIM-1 外参。
- NDT 解析到本轮外置研究 overlay，运行日志报告 NDT-OMP DIRECT7；分辨率 1.5 m、Source leaf 0.8 m。有效配置的地图是 `/home/ltc/flyagle/data/map_data/yas_north_0911.pcd`，SHA256 `7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054`；日志载入 40,161,958 点，0.8 m 下采样后 1,214,611 点。
- ESKF 解析到本轮外置研究 overlay，不是生产安装目录。滤波配置沿用 SIM-1；只将接口选择为该 SIM-1 NDT 实际发布的 `PoseWithCovarianceStamped /localization/ndt_pose`，没有改变 Q/R 或状态模型。
- launch 为各组件设置 `use_sim_time=true`，回放由同一输入中的 `/clock` 控制；使用统一 `replay_test_runner` 和 SIM-1 QoS overrides。
- 每次窗口从原始输入选取 5 s 初始化预热和约 82.994 s 初始化后连续数据；边界 Header、record time 和 clock payload 均由 runner 检查。未播放 468 s 全局包，也未使用已重定位初始化 record time 的 barrier 包作为源输入。

三次运行时实际解析的包前缀：

| 包 | 实际前缀 |
|---|---|
| `lidar_fusion_undistorition` | `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/lidar_fusion_undistorition` |
| `lidar_ndt` | `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r2_timestamp_baseline_2026-12-17/install/ndt_overlay/lidar_ndt` |
| `eskf_localizer` | `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa12r2_timestamp_baseline_2026-12-17/install/eskf_overlay/eskf_localizer` |

## 短窗回归结果

三次都通过输入预检、生产初始化接受、激活屏障、连续短窗完整播放和状态轨迹文件完整性检查。初始化 Header 均为 `1796629149193363904`，初始化 payload SHA256 均为 `ab00a2f90c463e7484af186f80dffac3b0a300f39c6ccc83306d68ff191c979e`。每次有 565 个 Estimate 状态行、21,090 个状态事件，包含 8,299 Kistler、8,298 IMU、3,664 Wheel 和 829 LiDAR 事件。每个输入消息身份多重集合相同。

但**重复性门失败**，所以这不是可用于 Map-A/B 精度归因的合格基线：

- 跨话题 callback 顺序第一次在初始化后约 2.6 s 分歧，运行 1 先处理 IMU，运行 2/3 先处理 Wheel。消息身份集合相同，但实际事件序列不同。
- 同一 LiDAR Header 的 829 条输出中，运行 2 与运行 1 有 501 条、运行 3 与运行 1 有 509 条位姿至少一个分量相差超过 `1e-6`。分量按物理单位分开统计：最大平移差分别为 5.49 cm 和 2.95 cm；最大 yaw 差分别为 0.000283 rad（0.0162°）和 0.000940 rad（0.0538°）。
- Estimate 轨迹最大位置差约 4.29 cm，位于状态 Header `1796629203090154000` 的 Z 分量。状态行数相同。
- 三次末端向量最大差约 0.2 mm，但末端一致不能掩盖中间反馈轨迹及 NDT Match 的差异。
- 三次初始化、激活和全输入计数一致；runner 最终状态为 `NOT_RUN`，因为跨运行轨迹/事件顺序重复性门没有通过。未放宽 `1e-6` 容差。

结果分类：短窗初始化与完整回放为 `PASS`；闭环重复性为 `NOT_RUN`；本轮 Map-A/B 精度比较为 `NOT_RUN`。事件顺序差异与不同实时 ESKF Seed/NDT Match 同时出现，是回放中闭环反馈的调度敏感性证据；尚不能将原因唯一归结为某个具体回调竞争。

## 50 ms 静态分支回归

实车 v1 源码的无 Kistler 静态变换分支保留原扫描 Header；只有成功执行运动补偿时才可改到帧尾。研究 overlay 增加了独立 Header policy 及 C++ 回归测试，覆盖：静态变换、Kistler 缺失、预积分未就绪、CUDA 失败回退和真实 deskew 成功。测试通过。**没有修改生产融合源码**，该测试验证预期时间契约，不冒充已修复生产实车组件。

## 下一步边界

按 `AGENTS.md` 的重复性要求，当前不能据这三次运行继续做 Map-B 真实闭环因果比较。下一步需先让同一 SIM-1 输入在保持生产 ESKF/NDT 数学和参数不变时具有可重复的跨话题事件处理与闭环匹配，或设计同事件流内可比的分支执行方式。不要通过调滤波参数、改时间戳、改变 map 或放宽 runner 门槛来掩盖此差异。

外置目录中的 `runs/r3_map_a_short_v9/qualification.json`、`repeatability_audit.json`、三次 `event_trace.csv`、`seed_trace.csv`、`state_trace.csv` 和 stack logs 是完整证据。研究代码入口位于 `research/adaptive_ndt_20261210/fa12r2/` 和 `research/replay_test_runner/`。
