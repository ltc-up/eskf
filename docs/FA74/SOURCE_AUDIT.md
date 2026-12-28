# 源码审计

研究起点为 e87fbdb，当前工作树为单一研究 checkout。生产仓只读。所有构建和重放产物位于外置 eskf_build 与 eskf_data。原生默认配置及 D 参数未改。

| 源码 | 核查结果 |
|---|---|
| src/kalman_filter/imu_propagation.cpp | 原中点惯导，15D 右扰动，白噪声密度按 dt 离散。 |
| include/eskf_localizer/kalman_filter/directional.hpp | 新接触映射、链式 F/G、连续 OU 的位置速度联合噪声。 |
| src/estimation/delayed_replay.cpp | 仅研究宏启用方向过程。模式进入与退出随快照重放，保留 NDT 原更新。 |
| include/eskf_localizer/measurements/low_speed.hpp | 新增因果资格，输入为已融合的速度、角速度和新鲜横速。 |
| src/kalman_filter/eskf_filter.cpp | Joseph 更新、姿态 reset 和更新域检查保持原样。 |
| src/ros/eskf_node.cpp | 直接订阅 EAV26 原始 Wheel，旧 converter 仅在显式选择时启用。Wheel 是纵向 fallback。 |
| src/manager/imu_input_manager.cpp | 单路选择、配对偏移校准、时间连续检查与超时交接。 |
| src/ros/node_configuration.cpp | Bosch、VectorNav 各自使用旋转外参，未补偿两安装点的加速度差。 |
| CMakeLists.txt | ESKF_FA74_RESEARCH 默认 OFF。打开时仅 eskf_core 编译研究分支。 |

FA63 的姿态分轴结果显示姿态与偏置存在耦合。FA64 的固定零偏 9D 未证实综合收益。FA65 坐标审计纠正了 VN 轴向解释。FA66 的低速侧向模型及 FA67 的局部架构留下反例。FA68–69 的输入所有权与故障恢复机制保留。FA70 的 B27 对照、FA71 的事件分账、FA72 的跨时刻分解和 FA73 的三轴接触提供本轮基准。历史报告位于外置 experiments 下对应目录。

源码差异见 implementation.patch。测试覆盖共同输入噪声、杆臂与非零姿态、负速度、证据过期、配对交接、延迟跨资格边界、连续过程噪声与传播步长收敛。现有观测更新及重定位语义保持原样，重置会清空历史和资格。完整真实双 IMU 故障链及模式概率协方差未验证。
