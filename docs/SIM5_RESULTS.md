# SIM-5：车辆运动信息与融合候选筛选（阶段记录）

研究起点：`910c923`。生产工程未修改；复用 SIM-0 原始 bag、SIM-1 B 组 ESKF+NDT-OMP 输出和 SIM-2～SIM-4 结论。固定 GT 契约为 NED 位置转 ENU、NWU 姿态转 ENU、`local_origin` 到 `base_link` 杆臂 `[1.5,0,0.31]` m。以下只是同一条仿真轨迹的诊断，尚无新算法闭环结果。

## 文献与方法判断

- [Zhou 等，RINS-W](https://arxiv.org/abs/1903.02210)：非完整约束作为侧向速度伪观测，只在无侧滑分类成立时施加；零速也须独立检测。本赛道有明显侧偏，不能全程令 `vy=0`。引入分类器所需的可靠侧滑标签尚无。该方法本轮不实现。
- [Aiding of a low-cost strapdown inertial measurement unit using vehicle model constraints](https://ieeexplore.ieee.org/abstract/document/964672)：车体侧向/竖向速度约束可约束速度、姿态误差；其前提是轮胎无显著侧滑。现有 Kistler 已直接提供横向速度，另加同方向伪观测会造成相关信息重复计数。
- [A Dynamic-Model-Based Wheel Slip Detector，T-RO 2008](https://citeseerx.ist.psu.edu/document?doi=95cd61347d7bd3d7a3040e60c36f74d3a2b75b08&repid=rep1&type=pdf)：模型残差可用于检测滑移，但需要可靠车辆/轮胎参数。本阶段不开展参数辨识；先验证简单轮速一致性是否足够。

候选数学形式：若只选择一个纵向观测，`z_x = e_xᵀ(Rᵀv + ω×r)`，`r` 为对应传感器杆臂；已有 ESKF 的 Kistler 和 Wheel 模型正是这个形式。基于两源差值 `d=|z_K-z_W|` 切换时，差值只能表明不一致，不能判定谁正确；若再把差值作为独立观测，因其包含已融合 Kistler/Wheel 信息会使协方差过小。当前没有可靠的切换判别量，因此不加新伪观测。

## 输入与现行融合链

SIM-0 共 47,203 GT、47,200 Kistler、47,201 Wheel/转向及 47,197 Bosch IMU 原始样本。Kistler `velocity_raw` 为传感器坐标系 m/s，`status` 新鲜且为零、时间单调、非数值异常时有效；已知零结果且轮速 >5 m/s 时拒绝。Wheel 四轮角速度为 rad/s；现行适配器用后轮均值、半径 0.30672 m 与现有转向修正得 base 纵向速度。两源 Header 最近邻时间差 P95 为 0.188 ms。

`VelocityInputManager` 在 Kistler vx ≥1 m/s 且实际融合时抑制同期 Wheel；低速或 Kistler 不可用时 Wheel 回退。Kistler vy 可独立保留。Wheel 模型有 0.25 (m/s)² 方差底，并拒绝大于 5 m/s 的预测残差。SIM-1 B 的事件记录：46,579 Kistler、4,633 Wheel 接纳。该逻辑没有同时将两份高度相关的纵向信息当作独立更新。

## GT 对照结果

`research/sim5/probe_velocity.py` 从 SIM-0 原始 bag 以 Header 对齐，GT 平移到 base 后微分并旋转到车体系。Kistler vx 对照未作传感器 x 轴杆臂修正；其 y 杆臂为零，主要影响较小。Wheel 使用现行适配器公式。RMSE 单位 m/s；分类按 GT 速度、曲率和纵向加速度。

| 工况 | 样本数 | Kistler vx RMSE | Wheel vx RMSE |
|---|---:|---:|---:|
| 全程 | 47,200 | 0.142 | 0.260 |
| 静止 <1 m/s | 5,254 | 0.002 | 0.014 |
| 低速 1–10 m/s | 3,600 | 0.013 | 0.078 |
| 高速直道 ≥25 m/s、曲率 <0.005/m | 22,793 | 0.193 | 0.311 |
| 高速弯道 ≥25 m/s、曲率 ≥0.005/m | 7,761 | 0.077 | 0.276 |
| 加速 >1 m/s² | 16,601 | 0.167 | 0.268 |
| 制动 <−1 m/s² | 13,363 | 0.183 | 0.357 |

两源差值 >0.5 m/s 时有 2,244 样本；该组 Wheel 比 Kistler 接近 GT 的比例仅 0.94%，两者 RMSE 分别为 0.723 和 0.226 m/s。即使后轮左右速度差 <0.35 m/s（2,168 样本），Wheel 更准也仅 0.88%。故简单的四轮/后轮一致性不是本数据中识别纵向失真的充分条件，按差值转投 Wheel 会恶化结果。后轮左右线速度差绝对 P95 为 0.621 m/s，含转弯几何，不能直接解释成滑移率。

Kistler vy 对 GT base 横向速度加上传感器前向杆臂 3.157 m 的 `r_z×r_x` 项：全程 RMSE 0.020 m/s、绝对 P95 0.039 m/s，高速弯道 RMSE 0.020 m/s。这支持保留直接横向速度观测，也反对全程 `vy=0`。该对照使用 GT 数值微分及简化平面杆臂，不能作为传感器标定结论。

## 航向与阶段决策

SIM-3 记录的高速弯道 LiDAR Yaw 测量 RMSE 0.078°、全频状态 0.147°，两者采样频率不同，不能等同单次更新变差。ESKF 用 Bosch 陀螺传播 15D 状态并估计 `bg`，LiDAR 位姿更新修正姿态及相关零偏；生产 EKF、FAR 的状态/传感器契约不同。SIM-1 只保留约 3,126 行 `states.csv`，不足以按每个 LiDAR 间隔重建全频 prior/posterior Yaw 与零偏变化；不据此改 Yaw 过程噪声或增益。

**本轮未保留算法修改。** 轮速切换和侧向非完整约束缺少可分辨误判的输入证据；现有 Kistler vx/vy 在目标高速弯道已较准确。固定观测短窗口、全程闭环及重复性实验没有新候选可测，因此原始 B 组指标（XY RMSE 0.321 m、高速弯道横向 P95 0.345 m、Yaw P95 0.294°）仍是本阶段可报告的基线，不把诊断结果称为定位改进。后续若要继续融合精度研究，最小新证据是完整频率的 LiDAR Header prior/posterior 姿态与 `bgz`、原始 IMU Yaw 积分和 GT 对齐，先定位两次 LiDAR 更新间的误差；若仍无显著可改机制，应转向异常观测与失效恢复。

复算：在 ROS 2 Jazzy 和工程 install 环境执行 `python3 research/sim5/probe_velocity.py`；JSON 归档于外置卷 `SIM-5/velocity_probe.json`。本轮未执行构建，因为没有源码改动。

### 全频 Yaw 间隔检查

补充从 SIM-1 B 的完整输出 MCAP 读取 46,423 个状态，在各状态 Header 查找最近一次已接纳 LiDAR **测量 Header**（4,597 次），并与同时间 GT 对照。测量年龄 0–20、20–50、50–80、80–120 ms 的 Yaw RMSE 分别为 0.129、0.128、0.127、0.128°；各箱绝对 P95 分别为 0.283、0.278、0.275、0.279°。120–200 ms 仅 463 点，RMSE 0.134°。正常 100 ms 间隔没有可辨认的随时间增长，故没有证据支持单独修改陀螺传播或零偏过程模型。这里按测量 Header 分箱，**不是**更新实际执行后的年龄，也没有隔离速度/赛道工况；不能将它解读为单次 LiDAR 更新效果。复算脚本 `research/sim5/probe_yaw_age.py`，结果 `SIM-5/yaw_age.json`。
