# FA11: Map-B 观测精度向 ESKF 的传递验证

FA11 在一次原生 C++ 连续回放中，于同一回放事件流维护 primary/shadow 两个同步 ESKF。验证圈开始前，两臂均消费 Map-A；此后仅对 FA9 登记的 785 个 Scan Header 替换 NDT 位姿为 Map-A/Map-B 结果，其他传感器、事件顺序、初始化、协方差及观测质量字段一致。第一个替换观测前，两臂 scan-time 状态及 15D P 最大差均为 0；事件身份错配为 0。

在两臂共同的 6,979 个 Estimate Header 上，Map-A/Map-B 前端 XY RMSE 为 31.72/9.92 cm，ESKF 后端为 29.46/8.58 cm。固定观测 ESKF 的 XY RMSE 改善 20.88 cm（70.9%）；横向绝对误差 P95 从 28.34 cm 降至 11.10 cm。描述性同刻传递比为 XY 0.958、横向 0.863；这不是 Kalman 增益或协方差标定。

高速弯组（速度≥25 m/s、|曲率|≥0.005 m⁻¹）XY RMSE 改善 21.17 cm，横向绝对误差 P95 改善 19.12 cm。13 个 50 m 高速弯段中 10 段横向改善、2 段恶化至少 5 cm；Yaw 中位有轻微回退，故保留逐段误差交换结果。

F3 无 LiDAR 重放最终进入 LOST，事件日志少一个配对 Header，作为有边界的预测参考而非有效定位臂。F0 归档仅有 legacy `stamp_ns`，未证明其为真实 Estimate Header，因此不纳入主要配对结论。F1/F2 是固定观测替换归因，不是以各自 ESKF Seed 重跑 NDT 的闭环。Map-B 来自同一仿真地图/GT/TF/传感器模型下另一圈建图，不是独立物理真值地图。

结论：**VALID_POSITIVE_FIXED_OBSERVATION_MAPB_TRANSFER**。现有 ESKF 在本次固定观测干预中传递了 Map-B 的大部分精度改善；本结果支持继续做独立地图来源和 map-dependent Seed 闭环验证，但不签核生产地图、实车精度或滤波器标定。

完整计划、输入身份、逐帧和逐事件数据、门控、图表、构建产物及 SHA256 清单位于外置归档：
`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/REPORT.md`。

可复现入口：`research/adaptive_ndt_20261210/fa11/README.md`。
