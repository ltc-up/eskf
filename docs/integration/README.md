# 正式 NDT 接线补丁

`lidar_ndt_i8p2.patch` 仅包含 I8-P2 对正式 matcher 的增量，保留父工作区既有修改。
在 localization 根目录用 `git apply --unidiff-zero --check` 核查后以同样的 `--unidiff-zero` 选项应用；当前正式包已应用，不要重复应用。
外部 ESKF 仓库只管理 ESKF 包，故以补丁同步 NDT 对应改动，不把整个父仓库拷入外部仓库。

先构建/加载新版 eskf_localizer，再构建 lidar_ndt（新消息编译依赖）。默认仍发布旧 Pose 并关闭原子发布。
后续隔离验证需在 NDT ROS 参数中显式设 `publish_atomic_match:=true`，并在 ESKF YAML 设
`lidar.atomic_input: true`；两者 topic 都为 `/localization/lidar_match`。
`publish_atomic_match/atomic_match_topic` 是 ROS 参数，不是 NDT 内部自定义 YAML key。
ESKF 订阅两种入口之一；即使前端同时发布旧 Pose 和原子消息，每个物理观测也只融合一次。

附带地图等价性独立测试入口显式初始化 logger，复现 NDT 节点原有初始化顺序。
未修改生产日志实现；已有 lazy logger 初始化递归锁风险记录于验证报告。
