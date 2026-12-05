# 后续实验与GNSS参考接口（本轮不执行）

## 输入核查

仅读Loop8 metadata.yaml和现有消息/适配源码：`/vectornav/raw/gps`、`/vectornav/raw/gps2`为vectornav_msgs/GpsGroup，各12338条；`/vectornav/raw/ins`为InsGroup；也有`/sensor/vectornav/gnss/main`及main/pose、aux。Metadata只能证明话题和计数，不能证明定位质量。GpsGroup定义Header、group_fields、week/tow、fix/numsats、poslla/posecef、posu(NED stddev)、timeinfo/DOP；InsGroup包含insstatus(mode/gps_fix/time_error/imu_error/gps_error/gps_heading_ins/gps_compass)、poslla/posecef、posu/velu。

现有 `src/adapters/gnss_adapter.cpp::convert`在线逻辑要求fix==8，检查group POSLLA/POSU、仅XY、投影到配置datum高度且裁剪|E/N|<=1000m。GpsGroup本地枚举只列0..3，不能仅按枚举名称给8贴RTK fixed标签，后续必须对照驱动/设备协议与实录分布确认。此在线适配不宜直接复用为整圈离线真值通道，不能因为超1km裁剪而删除赛道参考。use_gnss继续0。

## 计划的离线参考记录

CSV/轻量MCAP字段：original_stamp_ns、record_stamp_ns、gps_week/tow、quality_fields_available、fix、numsats、insstatus原字段、lla_deg_deg_m、ECEF/ENU、NED stddev及转换后ENU covariance、datum、reference_point(antenna1/base/IMU)、lever_arm_m、attitude_source、time_alignment_delta_ns、quality_reason、calibration_id。缺字段用可用性标志/NaN，不用0冒充高质量。WGS84 ECEF→ENU原点共用map_1224配置datum，经核查map姿态与ENU约定后固定；保留ellipsoid/geoid高度差边界，不把Z当已校准。

天线杆臂必须从确认的车辆外参读取（I9配置VectorNav ant1等），base_ref=antenna_ENU-R_map_base*lever_base_ant；使用独立INS姿态及其质量，不能分别用候选姿态校准各组。Header先对齐再杆臂补偿，记录近邻/插值策略；不人为沿每候选最优延迟匹配。

仅在发车前共同高质量静止/低速窗口估计一个固定XYZ坐标偏置，用G0/共同地图datum与同一reference点建立一次校准ID；所有组复用。不拟合全圈轨迹，不为G1/G2/G3单独平移/旋转校准，不在线参与Seed、修正或融合。当前尚未实现这条提取/标定器，也未确认Loop8是否存在合格参考段，以上是接口合同。

## 第一圈规范

沿用I9-P2单播放器、发车前预热、一次/initialpose3d和单次activation、实时自身ESKF Seed；完整经过Pit，至少完成第一圈并覆盖恢复段。Pit参与所有滤波/Deskew/地图历史，离线赛道精度评价通过共同几何gate/固定时间区间排除，不能中途重初始化。赛道参考线/边界CSV与地图坐标核准后建立Frenet s/d、lap crossing和Pit mask；先冻结共同s/d/圈次再对照。复用I9 A相同第一圈MCAP，不能拿不同圈次直接宣称算法精度差异。

G0原CUDA-NDT+A、G1原small_gicp、G2 FAR-CUDA-GICP用相同实验固定R=XYZ .25m²/1°、地图/Seed契约；G3仅在历史事件接口与信息一致性完成后才有上线回放资格。先合成/短接口检查，再完整连续数据；Seed扰动收敛域实验是固定输入诊断，不能代替真实闭环。不得加载本轮未校准GNSS作为在线辅助。

记录配准P95/P99/max、缓存miss、GPU/Deskew资源竞争、队列和端到端年龄、有效匹配/融合、原Header Joseph修正及replay frontier区别。后续候选需相同圈段/速度/曲率组，不把低残差/低Fitness/稳定收敛当正确性证明。当前没有真实数据性能/精度/收敛改善或生产GO结论。


部署修订（用户确认）：所有I10实现、ROS编排与构建入口位于外部`eskf_localizer/experimental`。`experimental/lidar_ros`是原组件源码的冻结研究overlay（仍叫lidar_ndt，接口保持兼容）；原auto-eagle不新增包、不修改源码/配置。`reports/parent_restored_verified.txt`证实父工作区tracked diff和status与I10开始前逐字节一致。运行用原underlay加本轮外部ESKF/前端overlay，路径检查见source_overlay.bash。
