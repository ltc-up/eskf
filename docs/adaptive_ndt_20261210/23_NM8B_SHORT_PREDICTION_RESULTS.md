# Phase NM8-B：短时 Kistler 消融与 Source 验证

**状态：阶段收口；Kistler 中断恢复资格未通过，Source 仅有既有 69 帧筛选证据。** 本报告继承 NM8 的同步原生影子资格、时间戳审计、Kistler Jacobian 有限差分及 69 帧 Source 同次比较。未改生产默认值、ESKF 更新方程、原始 bag 或地图。

## 预注册与时间契约

研究入口、运行器和本阶段结果位于 `research/adaptive_ndt_20261210/nm8b/` 与外置结果目录。原始 GT Header 时间原点为 `1796629144183373000 ns`，ESKF 初始化状态 Header 晚 `6.246666 s`。NM7 的五个窗口标签使用原始 GT 原点；NM8 旧 shadow 分析将初始化 Header 与偏移混用，故其命名窗口整体错后 6.246666 s，不能视为窗口局部复现。

本阶段在候选运行前冻结 2/5 s 相对运动筛选条件、20% 且至少 2 cm 的改善幅度、两个独立高速弯、短时预测无系统回退及恢复无新失败的要求；Source 需在两个独立弯的横向绝对误差中位改善至少 5 cm，另设等点数和不同随机种子对照。

## Kistler 短时传播筛选

85.8 s 开发窗通过同次运行 N0/S0 原生镜像资格：K0/K0 为 89,611 次比较零差异；K1/K2/K3 的窗口前镜像比较分别为 89,603、89,600、89,607 次零差异。Header 半开区间策略在每个候选窗内准确作用于 500 个 Kistler 事件。候选只在 `DelayedReplay` 按事件 acquisition Header 重放时生效。

K1（屏蔽姿态行 6–8）在 2 s 的起点体坐标相对平移误差由 39.2 cm 降到 22.6 cm（改善 16.6 cm，约 42%）；但 0.5/1 s 分别增加 0.23/1.00 cm，5 s 增加 7.48 cm，10 s 改善 12.8 cm。世界坐标相对位移在 2 s 仅改善约 3.8 cm，绝对 XY 误差改善约 1.6 cm。该效应随评价坐标和时长而变化，且尚无第二个独立弯窗口复现，不能晋级。

K2（屏蔽 gyro-bias 行 9–11）在 2 s 仅改善约 1 mm，在 5 s 改善约 0.4 cm，在 10 s 的体坐标相对误差改善约 33 cm；绝对 XY 在 10 s 反而恶化约 35 cm。K3 在 2 s 复现 K1 约 16.6 cm 的体坐标相对改善，但 5 s 恶化约 12.6 cm，10 s 改善约 8 cm。以上单窗长时分歧不足以识别稳健机制；K3 长期冻结已被 NM8 判为发散，不在此恢复为候选。

早期研究 launch 漏启动 VectorNav→AHRS 节点；随后虽加入 AHRS 并修复研究 overlay 的 LiDAR best-effort QoS，`qualified_dev85_k0_retry2` 最终仍仅记录 3 个 `/localization/lidar_match`，启动日志显示 LiDAR 融合和 NDT 输入计数为零，ESKF 事件 trace 只覆盖约 1.5 s 初始化后缀。因此该回放为 `ENGINEERING_INVALID`，不构成正常前缀、5 s outage 或恢复实验。其他 K1/K2/K3 no-LiDAR 数据只保留为研究臂内部运动传播筛选，不能升级为系统中断结论。事件 CSV 中 Kistler 的 held-IMU Header 导出为零，本轮不能报告精确逐事件 held-IMU 时间差。

阶段后新增启动前 YAML 预检：runner 在启动 ROS 节点前检查本次实际 NDT、融合与 ESKF YAML 的话题连接、后端、地图文件及 bag topic metadata，保存有效 YAML 路径、topic inventory 与 SHA-256 到 `yaml_preflight.json`/manifest。事后检查发现 bag 没有可选 `/flyeagle/vectornav/raw/ins`；已改为从播放 topic 列表略过并显式记录。该预检能阻止配置不匹配的后续实验，但不能追溯性地使旧运行有效。

目前结论：K1 有一个 2 s 单窗信号，但坐标系、5 s 退化和缺少独立验证不支持真实运动学收益。K2 没有短时增益屏蔽收益；K3 继续作为压力反例。姿态/bias 独立贡献、正常前缀后的短中断、恢复表现与因果激活均为 `NOT_RUN`。不修改滤波器，也不声称 LiDAR 中断恢复改善。

## Source 0.2 m 同次比较

复用 NM8 的 69 帧数据并重新以同次 `source08` 作为 0.8 m 基准，`archive08` 只作复现校验。两者 69/69 帧点数和横向 GT 误差完全相同。0.2 m、生产 5000 点封顶、seed 42 的横向绝对误差中位改善 0.816 cm，45 帧改善、24 帧恶化，只有 7 帧改善至少 5 cm；七个短窗的中位数方向并不一致（其中一窗恶化 1.49 cm，其他窗改善约 0.95–6.47 cm）。0.4 m 中位横向改善约 0.04 cm。结论为 `VALID_NEGATIVE_OR_SMALL_SIGNAL`，不满足独立连续窗晋级门，生产仍维持 0.8 m。

等点数几何对照、随机 seed 敏感性及新独立连续窗 align 未完成（`NOT_RUN`）。独立 Source capture 两次尝试都未获得合格的 NDT Source/ROI/Seed，均为工程无效，不作精度结论。既有 69 帧对照仍不满足晋级门槛。

## 决策与未完成项

Kistler 直接增益解耦没有晋级资格；当前不继续比例扫描或滤波架构改造。短 outage 与恢复需要有真实有效 LiDAR 事件的前缀/窗口/后缀；held IMU 精确时间差需要修复事件级导出。0.2 m Source 不改默认配置；只有两个独立弯都达到预登记门槛且无直道/静止回退，才考虑固定观测和真实 Seed 闭环。研究 YAML 可以按实验修改，但需在每次节点启动前核对实际生效文件并记录 hash；生产配置保持不变。

仿真短时传播结果不代表实车定位精度或 20 Hz 性能。无 LiDAR 时大绝对误差包含窗口前长时间传播误差，主比较需看同一事件边界、同一起点的相对运动；本报告不将单个 2 s 结果推广为定位系统收益。

## 状态分类与验证

| 结论 | 分类 |
|---|---|
| 同次 69 帧 Source08 对比历史 archive08 一致；0.2 m 信号低于冻结准入门 | `VALID_NEGATIVE`（候选晋级）/ 小幅配对变化如实保留 |
| K1 单个开发窗存在时长和坐标系相关的无 LiDAR 传播差异 | `INSUFFICIENT_EVIDENCE` |
| K2/K3 可作为局部消融观察，但不能替代正常前缀 outage/recovery | `INSUFFICIENT_EVIDENCE` |
| `qualified_dev85_k0_retry2` 中断与恢复对照 | `ENGINEERING_INVALID` |
| 独立连续 Source 窗、等点数/随机种子拆分、因果 gain 激活 | `NOT_RUN` |
| 每次启动前 YAML/topic 预检功能 | `VALID_POSITIVE`（工具资格；不代表算法精度收益） |

本地研究 overlay 验证：`colcon test --merge-install --packages-select eskf_localizer` 通过 9/9 suites、183/183 tests；NM8-B Python runner 与脚本 AST 解析通过，研究 shell 脚本 `bash -n` 通过，`git diff --check` 通过。完整外置归档和文件散列见 `phase_nm8b_short_prediction_2026-12-12/REPORT.md` 与 `SHA256SUMS`。
