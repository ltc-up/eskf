# Phase I7 Loop10 A/B/C 输出连续性报告

日期：2026-11-29
代码基线：`bb7c6f2`（外部仓库初始提交）
运行标签：`ABC_i7_abc_0_600_final`

## 结论摘要

- Release 编译通过；`colcon test-result`：37 项通过，0 失败。
- 一次 600 s、1× Loop10 回放同时记录 A 正式事件输出与 10 条隔离 B/C 候选流。生产 Odometry、NDT Seed、Deskew、Observer、TF 全程仍使用 A/原有链路，B/C 未反馈进闭环。
- B 候选约 99.94 Hz；记录到 0 个重复 Header、0 个倒序 Header。A 有 38,990 条重复 Header 事件行，覆盖 34,322 个多事件时间戳组。
- C 的 20–200 ms 反馈时间常数都降低了跟踪期间的横向步长。C20 相比 B10 的横向步长 P95 从 2.154 mm 降至 1.002 mm；其与同时间戳最终 A 后验的 XY 差异 P95 为 3.56 mm。没有独立真值，不能把这些结果解释为精度改善。
- 截图中的 `map XY=(-179,423)` 未被本次 0–600 s 回放覆盖，最近的 B10 样本相距约 213.8 m。该异常的实际根因仍未定位。
- 当前建议：B10 作为低复杂度统一发布候选；C20 作为后续隔离验证的预测器候选。**不改变生产路由，不作部署选择。** C 的协方差没有校准语义，且单次回放不足以评价弯道绝对定位误差。

## 运行条件与复现材料

```text
bag: /media/ltc/T7/loop10_loc/loop10_loc_0.mcap
window: offset 0 s, duration 600 s, playback 1x
map: /home/ltc/flyagle/data/map_data/map_1224.pcd
ROS_DOMAIN_ID=1, RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
output.mode=ABC; GNSS continuous fusion OFF
```

地图 SHA256：`976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`。本次 NDT、global_init、Deskew 和 ESKF 配置分别为：

```text
ndt.yaml:        d969660ff25f4299e62d9e251adb1d987477279862eb685923e21b7370705635
global_init.yaml:9a8b9b1b7a23d9c9c9a756410a5334b8004c72eb211ba6d7791075dc0bbb6618
deskew.yaml:     d2399b6df25cbe270eea957240d45c9350399ea3d6575fcb1acb558ba827846d
eskf.yaml:       9a3eafff3e32a272ece2fab11390b27626503269fdc5839af2c45e3c7217d8bd
```

完整采集目录位于正式包的 `research/i6_9c_loop10/runs/ABC_i7_abc_0_600_final/`，包含运行日志、配置快照、遥测和分析结果；该目录也已归档到新加卷，不包含地图或原始 MCAP。轻量统计产物在 `research/i6_9c_loop10/analysis/`。复现及统计脚本为 `run_loop10_motion.sh`、`analyze_i7.py` 和 `loop10_recorder.py`。

## P0：正确性、构建与测试

修复 `DelayedReplay::at(t)` 的精确时间查询：多个已提交事件共享同一个 Header 时，返回该时间戳的最终后验快照，而不是首个事件后的中间状态。新增测试覆盖同 Header 查询、SO(3) 延迟修正与 predictor epoch reset。候选预测器在新初始化/重定位 epoch 时清除旧历史并重置发布调度，避免跨 epoch 修正。

Release build 成功。完整现有测试结果为 37 项通过、0 失败。没有在最新 epoch-reset 小修复后再次运行 ROS 回放；该修复只触及候选 predictor 的重置路径，采集本身在该修复前完成。代码在采集时已按首次初始化清空 predictor；本次运行未发生重定位。

候选数据头时间保持传感器时间，没有伪造时间戳。B/C 候选各自无重复/倒序 Header，频率约 99.936–99.940 Hz，正常 Header 间隔中位数 10.000128 ms。回放停顿/覆盖缺口造成最大 Header 间隔约 310–320 ms；调度跳过无 IMU 覆盖的时间槽，不以墙钟填充。

## P1：A 输出跳变证据

A 流 279,339 行、240,349 个唯一 Header，无倒序 Header；38,990 行属于重复 Header 事件，34,322 个 Header 时间包含多个事件。按每组首末状态计算的同 Header 净修正：

| 量 | P50 | P95 | P99 | 最大 |
|---|---:|---:|---:|---:|
| XY 修正 | 0.433 mm | 2.492 mm | 4.859 mm | 190.613 mm |
| yaw 修正 | 4.00 µrad | 78.45 µrad | 165.09 µrad | 427.29 µrad |

最大 XY 修正在 bag 开始后约 6.24 s，Header 为 `1792252428758553088 ns`。同一 Header 的两次正式 A 输出从约 `[0.321, -131.807] m` 更新到 `[0.504, -131.859] m`；附近 NDT 位姿在该 Header 前 14.45 ms 到达，位置约 `[0.522, -131.869] m`。这与延迟 NDT 观测在相同 Header 传播/提交后形成的后验修正一致，直接证明 A 的异步事件发布会暴露同时间戳中间态及后续修正。它只解释该最大样本，不能说明截图位置的主要根因。

跟踪稳定段的同 Header 更新中位数和 P95 远小于 190 mm 最大值。异常大位移主要出现在初始化/延迟观测覆盖阶段；不能单凭重复 Header 计数认定整个 Loop10 锯齿由发布机制导致。截图坐标不在本次窗口，且本次未进行 NDT/Kistler/Wheel/IMU/杆臂项的因果分解，因此对于用户指出的具体横跳，根因未定。

## P2/P3：A、B、C 和等待时间对照

以下横向 P95/速度一致性误差只统计状态为 TRACKING 且车速大于 1 m/s 的样本。横向步长为相邻 10 ms 候选位置在当地行进方向法向上的位移；反向计数使用分析脚本中的运动反向阈值。位置导数—车体 Twist 误差只表示两个观测流的一致程度，不是独立真值误差。

| 候选 | 参数 | 频率 | 横向步长 P95 | XY 差于最终 A 后验 P95 | 位置导数 vs Twist P95 | 反向样本 |
|---|---:|---:|---:|---:|---:|---:|
| B0 | 0 ms frontier delay | 99.940 Hz | 2.150 mm | 同 Header 中位误差 0；完整对照见 CSV | 0.345 m/s | 0 |
| B10 | 10 ms frontier delay | 99.936 Hz | 2.154 mm | 中位数 0；P95 0.465 mm | 0.341 m/s | 0 |
| C20/10 | τ=20 ms / 10 ms delay | 99.936 Hz | 1.002 mm | 3.56 mm | 0.202 m/s | 0 |
| C50/10 | τ=50 ms / 10 ms delay | 99.936 Hz | 0.738 mm | 8.54 mm | 0.181 m/s | 0 |
| C100/10 | τ=100 ms / 10 ms delay | 99.936 Hz | 0.615 mm | 16.98 mm | 0.185 m/s | 0 |
| C200/10 | τ=200 ms / 10 ms delay | 99.936 Hz | 0.538 mm | 34.32 mm | 0.213 m/s | 0 |

C 时间常数越大，横向步长更小，但对最终原始后验的跟踪误差也逐渐增大。总 XY 步长 P95 约 79.1 mm，各模式接近，主要是 10 ms 内真实前向行驶距离，并不表示横向跳变。候选流无反向位移样本。稳定段 B 的 10 ms yaw 差分 P95 约 0.000619 rad；C20 与 B10 的同 Header yaw 差异 P95 约 `7.91e-5 rad`。更多 P50/P95/P99/最大值、B0/B10 相同 Header 差值及 0/10 ms 接收延迟见 `analysis/summary.json` 和 `analysis/candidate_metrics.csv`。

B10 相对 B0 的共同 Header 接收时间差中位数 10.049 ms、P95 13.195 ms、P99 16.027 ms。其同 Header XY 差值 P95 1.678 mm、P99 3.977 mm、最大 190.491 mm（最大值来自启动期间延迟观测）。因此 10 ms 等待确实带来约 10 ms 端到端到达延迟，同时多数样本能获得更完整的同 Header 后验；等待不能消除之后到达的超迟观测修正。

在 0ms 与 10ms 两条 C 流中，τ20 的同 Header XY 差值 P95 0.615 mm，τ50 为 0.487 mm，τ100 为 0.470 mm，τ200 为 0.511 mm。对应接收时间差中位数约 10.04 ms。0/10ms 对照的变化包含候选计算所见的同 Header 修正，不应用作平滑参数优劣排名。

位置和速度反馈按独立一阶误差反馈、姿态在 SO(3) 切空间反馈；此简化 Predictor 不等同 PX4 的完整输出预测器，也没有联合状态观测器的约束。位置导数与速度通道 P95 不一致在 C20/C50/C100/C200 分别约为 0.202/0.181/0.185/0.213 m/s；C50 指标最低，但 C20 对原始后验偏离较小。由于速度来源/时间对齐和输出延迟同样影响该度量，不能仅凭该指标宣称 C 改进了真实运动学。

![A/B/C 候选输出对照](</media/ltc/新加卷/autoeagle/eskf_data/archive/i7-i8-repo-results-20261218/analysis/i7_candidate_comparison.png>)

## 闭环状态、边界与剩余风险

`/eskf_state` 统计：UNINITIALIZED 73 个一秒样本，INITIALIZED 5 个，TRACKING 5,956 个，DEGRADED 20 个，LOST 3 个。启动约 7.3 s 后初始化/激活并进入 TRACKING。约 214 s 出现 Bosch 数据间断，主备 IMU 和 Deskew 位姿覆盖短时中断，ESKF 进入 DEGRADED 约 2.0 s、LOST 约 0.3 s，随后 Bosch 恢复、NDT 匹配恢复并回到 TRACKING。这个短暂失锁属于有效运行的一部分，但稳定段连续性统计排除了该窗口。运行共记录 11,835 条 `/localization/ndt_pose`；没有 `TARGET_TOO_SMALL`，仅有一次启动时因 Deskew pose history 尚未建立而打印 `no pos_data around timestamp`。

本次仅覆盖 Loop10 从 bag 起点的 600 s，没有覆盖图示 `(-179,423)` 附近；没有运行完整 Loop44、没有独立真值、没有把 C 路由到正式输出，也没有验证平滑输出协方差。不能用此次结果作定位精度优于原 EKF 或实车可靠性的结论。下一步应围绕确切目标窗口采集同一后验的 A/B/C，评估弯道横向误差和输出状态年龄；在此之前保留 A 生产路由。历史 I5/P2 结果和本次 map_1224 Loop10 结果配置不同，不应混作同一基线。

归档目标为新加卷现有验收目录下的 `i7_loop10_2026-11-29/`；不复制原始 bag 或地图。
