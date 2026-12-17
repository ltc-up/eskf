# FA12-R3：Map-A/Map-B 实际闭环诊断

## 结果

两个分支都从 SIM-1 同一已认证短窗输入启动，使用仿真融合配置、仿真外参、瞬时点云和原生 NDT-OMP；地图之外的启动配置与 ESKF 参数相同。每个分支独立运行一次，分类为 `DIAGNOSTIC_ONLY`，不作为重复性能验收。两次运行的输入 bag SHA256 相同：`382298545eb721f08b93b45287d713ec970d226b39ab7c1aaaf6667b47a79ff1`。

验证范围为 Scan Header `[1796629460668958976, 1796629540669686016]`。Map-A 完整窗口 Match `797` 条、状态样本 `532` 条；Map-B 分别为 `798` 和 `532`。两臂共有 `796` 个 Match Header、`532` 个 Estimate Header。状态轨迹为稀疏诊断输出，约 6.6 Hz，不代表 100 Hz 全状态记录。

Map-B epoch 1 的首个 NDT 输出 Header 为 `1796629460668958976`，预注册切换 Header 为 `1796629460668958976`；首帧正好命中门限。验证窗口内 Map-A 的输出均为 epoch 0，Map-B 均为 epoch 1。所有验证 Match 均有对应地图 epoch 记录，没有因切换前的在途扫描把旧地图结果归入 Map-B。

| 地图 | 输出 | 轴 | 帧数 | RMSE | 绝对误差 P50 | P95 | 最大值 | 有符号均值 |
|---|---|---|---:|---:|---:|---:|---:|---:|
| Map-A | NDT Match | XY | 797 | 0.316 | 0.242 | 0.569 | 0.746 | 0.275 |
| Map-A | NDT Match | Lateral | 797 | 0.157 | 0.099 | 0.331 | 0.453 | 0.054 |
| Map-A | NDT Match | Longitudinal | 797 | 0.274 | 0.184 | 0.547 | 0.730 | 0.161 |
| Map-A | NDT Match | Yaw | 797 | 0.090 | 0.057 | 0.177 | 0.242 | 0.052 |
| Map-A | ESKF Estimate | XY | 532 | 0.297 | 0.240 | 0.513 | 0.536 | 0.267 |
| Map-A | ESKF Estimate | Lateral | 532 | 0.153 | 0.110 | 0.297 | 0.397 | 0.055 |
| Map-A | ESKF Estimate | Longitudinal | 532 | 0.255 | 0.203 | 0.494 | 0.524 | 0.186 |
| Map-A | ESKF Estimate | Yaw | 532 | 0.139 | 0.104 | 0.279 | 0.374 | 0.036 |
| Map-B | NDT Match | XY | 798 | 0.099 | 0.074 | 0.182 | 0.322 | 0.084 |
| Map-B | NDT Match | Lateral | 798 | 0.060 | 0.032 | 0.126 | 0.303 | 0.001 |
| Map-B | NDT Match | Longitudinal | 798 | 0.079 | 0.048 | 0.159 | 0.321 | -0.007 |
| Map-B | NDT Match | Yaw | 798 | 0.057 | 0.038 | 0.110 | 0.193 | 0.030 |
| Map-B | ESKF Estimate | XY | 532 | 0.098 | 0.083 | 0.170 | 0.272 | 0.086 |
| Map-B | ESKF Estimate | Lateral | 532 | 0.069 | 0.041 | 0.122 | 0.215 | 0.017 |
| Map-B | ESKF Estimate | Longitudinal | 532 | 0.070 | 0.045 | 0.140 | 0.272 | -0.019 |
| Map-B | ESKF Estimate | Yaw | 532 | 0.105 | 0.082 | 0.183 | 0.264 | 0.024 |

Map-B 相对 Map-A 的同 Header 描述性改善：Match XY RMSE `0.316 → 0.099 m`；ESKF XY RMSE `0.297 → 0.098 m`。共同 Estimate Header 上，XY 误差差值 `|A|-|B|` 中位 `0.157 m`、均值 `0.181 m`；横向绝对误差改善中位 `0.064 m`。共同 Match Header 上 XY 配对改善均值 `0.191 m`。前后端改善比例仅作描述，不解释为 Kalman 增益。

高速弯状态样本：Map-A `112` 帧、XY RMSE `0.299 m`、横向 P95 `0.386 m`、纵向 P95 `0.431 m`、Yaw P95 `0.268°`；Map-B `112` 帧，对应 `0.104 m`、`0.199 m`、`0.102 m`、`0.214°`。高速直道状态 XY RMSE 为 Map-A `0.269 m`、Map-B `0.100 m`。

两臂验证窗口内 NDT Match 均全部被记录为接受（Map-A `797/797`，Map-B `798/798`）；本次窗口没有 NDT 拒绝样本。Map-A/B 单次轨迹未做独立重复，异步回调次序和启动状态差异未被分离，因此上述收益是有效诊断信号，不是严格单变量因果量。

ESKF 事件轨迹中，Map-A/Map-B 各有 `797`/`798` 条验证窗 LiDAR 事件，全部接受并标记融合。NIS 中位数为 `0.103`/`0.064`，P95 分别为 `0.469`/`0.277`。事件记录包含创新和实际 frontier 修正，但当前记录未导出逐次 LiDAR 更新的完整 K 矩阵，不能据此声称完成了逐事件 Kalman 增益分解。周期性 NDT 控制台样本的匹配耗时 P50/P95/max 为 Map-A `9.000/35.000/54.000 ms`、Map-B `8.000/36.000/54.000 ms`；该日志未按扫描 Header 逐帧记录，NDT 迭代数也未输出，不能用于 20 Hz 签核。

## 结论

1. **Map-B 的精度收益通过真实反馈闭环保留。** ESKF 使用自身实时状态生成 Seed，独立运行 NDT 并将 PoseWithCovarianceStamped Match 送回 ESKF；验证窗口状态 XY RMSE 约 `0.098 m`，接近 FA11 固定观测的 8.58 cm 结果。
2. **高速弯横向误差明显降低，但单次结果尚未完成性能验收。** 本次高速弯横向 P95 从 `0.386 m` 降到 `0.199 m`；与 FA11 17.12 cm 的不同在于本轮是单次闭环、稀疏状态输出和不同运行事件调度。
3. Map-B 同时改善了本次纵向与 Yaw 指标，没有看到横向收益通过明显跨轴恶化换取。地图改善进入后端后仍留下约 9.8 cm 总体 XY RMSE、约 `0.214°` 高速弯 Yaw P95；这次结果不能区分剩余误差来自运动传播、地图残差还是滤波响应。
4. 现有实验证明闭环可运行、Header 门限和地图 epoch 切换生效。Map-B 进入正式重复性能验证前，应补运行间波动样本，并采集更高频 Estimate Header 与逐事件 prior/posterior/K/NIS；当前输出不足以签核 20 Hz，也不足以重新标定观测协方差。

## 时间和运行资格

两臂都通过 SIM-1 输入、初始化、消息交付和完整短窗检查。当前 Map-B 配置使用统一 runner 复用 Map-A 已认证的派生 bag；派生初始化记录/Header 的 6.78 ms 屏障偏移小于生产 20 ms 交付限制。Map-B 首次启动因 runner 在证书校验前将派生记录时间重新按原始 5 ms 门槛检查而得到 `NOT_RUN`；修复研究输入复用脚本后，第二次启动通过。失败尝试未产生估计输出，不计入实验臂。

两臂使用 PoseWithCovarianceStamped 实时观测接口，这与 FA11 固定观测使用的 atomic LidarMatch 质量路径不同。未修改生产算法、ESKF 参数、原始 MCAP 或地图文件。此次没有执行 Map-B 多次独立运行，故未估计运行间精度波动或误差相关置信区间。

逐帧 CSV、结构化统计和运行资格文件位于 `results/closed_loop_diagnostic_v1/`、`runs/map_a_diagnostic_v3/` 和 `runs/map_b_diagnostic_v2/`。
