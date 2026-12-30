# ESKF Localizer · FA82

ROS 2 Jazzy 赛车定位研究分支。15 维误差状态滤波器使用 IMU 传播，在物理 Header 时间重放速度和地图观测。**仅用于隔离验证，禁止接入车辆控制。**

- [工程决策、健康契约与部署边界](docs/FA82/DESIGN.md)
- [验收结果和限制](docs/FA82/REPORT.md)
- [外置构建与复验](docs/FA82/REPRO.md)
- [实车配置](config/eskf_localizer.yaml) · [仿真配置](config/simulation.yaml)

遵循 AGENTS.md，在研究仓唯一工作树上使用外置 eskf-workspace。FA81 基准保留在 codex/fa81-rc。历史实验配置包含已删除的键，不能直接加载到本版。

## 接线

启动前发布静态 TF。实车模板优先使用 TF，仿真模板保留独立回退值。Bosch 为主，VectorNav 为备，Kistler 分轴融合，原始 EAV26 Wheel 补纵速。四云 Radar 为具备该能力的部署提供低速横向观测。GNSS 默认关闭。外部配准器接收 Seed，将车体位姿反馈到 NDT 输入。初始化与激活分开，服务包括 trigger_node、set_sensor_modes、get_historical_pose、relocalize。

|接口|用途|
|---|---|
|/eskf_review/seed_odom|独立配准初值，不能用于控制|
|/eskf_review/ndt_pose|前端反馈的地图位姿|
|/eskf_review/odom|Raw 后验与协方差，提供配对参考|
|shadow/D、shadow/D_health|后轴连续估计与同 Header 有效性。D 可能在锁止后继续记录|
|shadow/D_checked、shadow/D_checked_health|启用 eskf_d_pair_gate 后的隔离消费接口|
|/eskf_state、diagnostics|总体状态及输入诊断，不能单独授权消费|

位姿在 map，速度在 base_link。命名空间不会重写绝对名称。更换 Raw 话题时同步改配对门 raw_topic。launch 中 start_research_d_pair_gate 默认关闭。实际验收在独立网络中以 /B 或 /R 接线，并使用能够校验配对的隔离 Observer。生产 Observer 需要独立集成评审。
