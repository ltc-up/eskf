# ESKF Localizer

ROS 2 Jazzy 赛车定位候选模块：15D ESKF、物理 Header 延迟重放、按轴速度源管理、低速方向性 NDT 信息管理及独立连续输出 D。

**本版仅供控制隔离的集成评审和录包验证。禁止正式控制接管。** 原有 EKF 与 Converter 不得与该模块在同一图内重复发布。

- [接线与启动](media/integration.md) · [内部设计](media/design.md) · [GNSS](media/gnss.md)
- [实车](config/eskf_localizer.yaml) · [仿真](config/simulation.yaml)

遵循 AGENTS.md：唯一研究工作树、外置 eskf-workspace 构建。实车模板使用原生产话题，TF 优先；仿真只覆盖自身外参与输入。历史研究归档保留于 FA82 原提交 2834bf9 和外置实验目录，不随模块安装。

持续保留消息 Header、健康门控和重定位授权。D 的协方差尚未独立标定，不能用 Raw 的协方差冒充。Loop7 故障后恢复、长停横漂、低速 Radar 丢失和真实车端负载仍是控制接管阻塞项。
