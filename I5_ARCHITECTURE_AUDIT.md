# I5 工程架构审查（源码与现有证据，2026-11-22）

本文件是整改前的审查记录，不是 I5 全包验收报告。I4-P1 基线见 `build/loop44/logs/full/REPORT.md`。现有 I5 窗口试跑缺少完整 Deskew/NDT 闭环，不能用其轨迹、Seed 或 LiDAR 接纳数宣称验收。

## 架构对照

| 项目 | 生产 EKF / converter | FAR-LIO | 当前 ESKF | 结论 |
| --- | --- | --- | --- | --- |
| Executor 与回调组 | EKF 10 线程；预测 timer、pose、twist、NDT、LIO 各自独立 MutuallyExclusive group；初始化、planner、服务在默认组。converter 6 线程，但所有订阅和两个 wall timer 都在默认组，节点内部实际串行。 | `tam_state_estimation_node` 用周期 `function_queue_callback` 调用 watchdog 和 `step()`；节点源码未显式分配 callback group，不能据此声称多线程并发。 | 2 线程；Bosch/VN 共用独立 MutuallyExclusive 接收组；LiDAR、GNSS、Kistler、Wheel、状态 timer、初始化和服务均在默认组。另有一个 FIFO IMU Worker。 | 独立接收组有价值；线程数本身不保证传播实时。 |
| 接收与计算 | EKF pose/twist/NDT 回调校验后入各自队列，steady timer 串行预测和更新；队列锁仅包住 push/pop。converter 缓存最新传感器值，10 ms timer 输出。 | Watchdog 更新通道有效性，周期模型计算；`IMUHandler` 按有效性选择/平均输入。 | IMU 接收仅转换、入 2048 FIFO；Worker 的 `onImu()` 在共享 `mutex_` 内选择、Replay、pending 重试、发布。LiDAR `onLidar()` 在同一锁内 Replay。 | FIFO 防 DDS 回调被计算直接占用，但无法防 Worker 被 LiDAR Replay 阻塞。 |
| 时间与缺失 | 6D EKF 按 `ekf_dt` 定时预测，短时无 IMU 仍有车模预测；converter 在 Bosch 接收的 steady time 超过约 50 ms 后改用 VectorNav。它并未证明 15D 惯性状态可无界外推。 | 用 timeout/status 标记通道并在周期计算中选择有效输入；模型为车辆运动模型，不直接移植其零输入惯性预测。 | Header 时间驱动 15D 传播；选中输入时间、Replay 状态时间、ROS 当前时间、steady 接收时间各有独立语义。 | 25 ms 数值步长、源失效时间和最大无观测外推时间必须分开。 |
| 延迟观测 | EKF 定时预测并按延迟历史更新；传感器回调不执行重算。 | 周期处理中做 delay compensation 和协方差扩大。 | `DelayedReplay` 在插入延迟观测时原子回放后缀；pending 在每次 IMU 提交后重试，最多 8 件和约 3 ms 预算，但单次 Replay 不受该预算限制。 | 保留原子 Replay；避免在接收回调和持有公共锁时做重算。 |
| 输出/恢复 | EKF 定时输出；converter 原样使用最后样本/备份。 | Watchdog、StateMachine 驱动有效性和降级。 | 已有自动初始化、显式 relocalize、HealthMonitor、Seed 新鲜度保护。 | 保留已验证接口和 15D 数学；长缺口冻结旧状态并改新时间戳不得上线。 |

生产 EKF 参考：`ekf_localizer/src/ekf_localizer.cpp:76-139,255-350,580-690`、`src/ekf_localizer_node.cpp:28`；converter：`ekf_converter/src/ekf_converter.cpp:87-126,264-273,380-433,630`。FAR-LIO：`ros_packages/tam_state_estimation_node/include/tam_state_estimation_node/node.hpp:198-309,319-390`、`lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/submodules/imu_handler.hpp:49-175`。当前 ESKF：`src/eskf_node.cpp:235-395,745-980`。

## 183 秒证据与尚未闭合的链条

- 原始 bag 180–187 秒附近 SQLite 记录间隔最大：Bosch 13.321 ms，VectorNav 14.487 ms；I4 诊断却记录约 139 ms 回调空档且 Header 间隔约 13 ms。故至少部分空档发生在 bag 记录之后；DDS 接收、Executor 调度、线程被抢占的具体边界仍未通过同一时钟逐包证实。
- FIFO 单独加入时，日志见 `data/rosbag/loop44/i5_window_183/launch.log`：接收空档 140–420 ms，FIFO 峰值 358、最大等待 2.08 s。无丢帧不能代表实时。
- 双线程和独立接收组试跑见 `i5_window_183/launch_mt.log`：最大接收间隔 10.172 ms、队列等待 201.303 ms、深度 61、丢弃 0；Worker 锁等待达 50.892 ms，Replay 达 27.869 ms。接收改善，传播积压未消除。此运行未形成有效 LiDAR 闭环。
- 另一次 fallback 关闭试跑的 `i5_architecture/fallback_off_183_full/launch.log` 在 Header 1763205603 附近记录接收间隔 7.916 ms，却有队列等待 107.145 ms、锁等待 46.057 ms、Kistler Replay 12.398 ms、pending 重试 14 件；这直接区分了接收与传播延迟。该运行同样缺少完整闭环。
- 尚欠同配置的 DDS 接收时间、所有回调起止、线程调度和正式 220 秒及 917.804 秒回放。不能把 Executor 饥饿、DDS 丢包或 CPU 调度任何一项单独定为最终根因。
- 核查 I4-P1 原日志后发现一个基线限制：`build/loop44/logs/full/deskew.log` 在启动后持续报告 `No speed source, motion compensation disabled`；`script/rosbag_play.sh` 未放出实际存在的 EAV25 raw wheel，也未放出历史派生 `/localization/wheel_velocity`。因此 I4-P1 的 Deskew 节点确实在运行并输出了云，但其运动补偿速度输入并未建立。正式对照必须先固定同一条真实输入链，不得把 I4-P1 误称为已验证的有速度补偿基线。

## 缺陷和风险（按证据等级）

1. **确认，严重：接收与传播积压。** `src/eskf_node.cpp:810-910,939-1005` 的 IMU/LiDAR 均在同一个 `mutex_` 内执行 Replay，LiDAR 和 Kistler 后缀回放可使 Worker 等待 46–51 ms，队列可继续累积。需收敛为轻量接收和唯一计算所有者，并以最大队列年龄、传播滞后而非丢帧率验收。
2. **确认，严重：长缺口无备份会锁存。** `src/adapters/imu_adapter.cpp:145-163` 在 Bosch 超过 50 ms 后置 `bosch_unusable_`，后续 Bosch 只能等待其他源跨过旧 `last_output_ns_`；fallback 关闭则无法自动恢复。此行为由现有 `BoschGapWithoutBackupWaitsForBridge` 测试确认。要先证明是真传感器缺口还是回调积压，再设计有物理状态传播和协方差增长的有限预测或 LOST 后重初始化；不得只改状态时间。
3. **确认，重要：输入前沿与滤波前沿可分离。** `imu_adapter.cpp:166,223` 在 Replay 接纳前推进 `last_output_ns_`；`eskf_node.cpp:867-875` 在 Replay 接纳前更新 `last_imu_`。如果 Replay 拒绝，`trackingState()` 和诊断可把选中样本误认为已传播。应分别报告 source-last-received、selected-last-emitted、Replay-committed 时间，健康和 Seed 只看 committed 状态。
4. **确认，重要：历史插值约束不一致。** `src/core/delayed_replay.cpp:61-83` 对短缺口分步积分，但 `:236-248` 的 `at()` 对事件间查询直接单步 `propagate`，在 25–50 ms 区间会返回失败。应复用相同的有界传播辅助函数，保证历史服务与事件回放一致。
5. **确认，重要：健康时间可倒退。** `src/manager/health_monitor.cpp:19-25` 每次接纳迟到观测都用其旧 Header 覆盖 `last_good_ns` 和 `last_observation_ns_`；Replay 支持迟到事件，因此新鲜度可能被旧事件拉回。应用最大已接纳时间，且区分观测事件时间与滤波状态时间。
   同一段逻辑还把 `INITIALIZATION` 当作非 IMU 观测；`src/eskf_node.cpp:412` 初始化时调用 `record(..., true, ...)`，可在没有任何实际观测更新时把健康状态推到 `TRACKING`。应只以真实融合观测推进聚合观测时间。
6. **待验证：pending 和 Replay 放大。** `src/eskf_node.cpp:526-654` 的每 IMU 重试预算不限制单次 Replay，回放后缀成本随历史和积压增加；已有单次 27.869 ms 证据，但是否形成持续正反馈需正式闭环测量。
7. **待验证：显式 relocalize 对齐。** `src/eskf_node.cpp:419-483` 允许 pose 与 `last_imu_` 相差 500 ms，`InitializationManager::initial()` 以两者最大时间标记旧位置，属于与长缺口重锚相似的物理一致性风险。需按 Replay 已提交时间与所请求姿态时间验证，不能用旧状态当新 Seed。
8. **参考工程自身缺陷，不复制。** 生产 EKF `ekf_localizer.cpp:286-300,335-344` 在不同 callback group 下读取队列 `size()/empty()` 时未始终持有队列 mutex；该数据竞争不是可复用机制。

## 最小整改顺序及保留项

1. 先以正式链路重建诊断窗口：`eskf_test.launch.py`、`lidar_deskew_i4.launch.py`（包含独立姿态估计）、`lidar_ndt_only.launch.py use_sim_time:=true`、正确 VectorNav sim、global_init、base_observer、白名单 bag 从 0 秒连续运行。运行前核对 EAV25 Wheel 来源：现有 `rosbag_play.sh` 白名单中没有 EAV25 原始 wheel，也没有 EAV26 数据；不能借无速度的 smoke launcher 判断 Deskew/NDT 性能。若要启用实际速度补偿，需在原始输入白名单中加入 EAV25 raw wheel，并启动生产 wheel_velocity 单一发布源，然后重新测基线；不能直接播放历史派生速度当作本轮定位输出。
2. 架构首选将各传感器接收回调压缩为校验、时间记录和有界入队；单一计算所有者按 Header 时间提交事件并独占 `DelayedReplay`，不在公共接收锁中执行 Replay。保留当前双线程 Executor 仅服务接收调度；现有 IMU Worker 可改成统一计算 Worker，而非再增加线程。精确事件顺序、初值/重定位作为串行控制事件、服务快照与发布的所有权需在实现前定义。若正式闭环证明生产式分组+短回调已够用，可撤回额外 Worker。
3. 单独修正已确认的时间语义、`at()` 插值、健康时间单调性。保持 25 ms 数值积分步长；50 ms 仅为当前短时保持上限，不能兼做故障或恢复判据。保留 VectorNav 已校准桥接、15D Q/R、门控、NDT 120 ms Seed、新航向修复、初始化及显式重定位接口。
4. 故障注入覆盖重复、乱序、短/长缺口、主备切换、积压、迟到观测和恢复，再做从 bag 起点的 220 秒同配置对照（fallback 开/关）、正式九宫格全包回归和生产 EKF/I4-P1 对比。验收记录 ROS 接收间隔、Header 间隔、FIFO 年龄、Replay/重试耗时、Replay committed 与发布的 Header 差、NDT Seed 年龄、LiDAR 接纳、LOST/恢复和轨迹连续性。

研究大文件指定的 `/media/ltc/新加卷/autoeagle/` 当前挂载为 `ntfs3 ro`，不可写；在卷变为可写前只能使用现有工作区的小型审查记录，不应复制 bag/地图。

## I5 本轮整改和短测（2026-11-22）

用户本轮限定为代码、编译和短时间测试；**未执行 917.804 秒全包**。以上架构对照和缺陷清单记录的是整改前状态，下面记录整改后的实现和证据。

### EAV25 与 Deskew

- 复用 `/home/ltc/flyagle/auto-eagle-main/src/a2rl_localization/wheel_velocity/src/wheel_velocity.cpp` 对应的正式 `install/wheel_velocity/lib/wheel_velocity/wheel_velocity`，没有新写轮速节点。正式 `script/rosbag_play.sh` 白名单补入真实 EAV25 `wheels_speed_01`、`psa_status_02` 和 `/imu/vectornav/data`；旧版 wheel_velocity 从这些原始输入实时发布 `/localization/wheel_velocity`。ESKF 配置 `use_legacy_wheel_twist=false`，故此速度只供 Deskew，不进入 ESKF 速度观测。没有播放历史派生定位速度或把 EAV25 冒充 EAV26。
- `lidar_pose_estimation.cpp` 的 `No speed source, motion compensation disabled` 表示没有可用轮速/Kistler 时平移速度和运动加速度置零；AHRS 角速度和姿态传播仍运行。新短测只在启动时出现一次该提示，随后持续 `Speed source: kistler weight ...`。运动段原始轮速 22.875–22.975 rad/s，对应旧版实时输出约 6.99 m/s；Deskew debug 的 IMU 点速度 x=6.11 m/s、y=0.068 m/s，非零运动加速度，姿态输出唯一发布者为 `lidar_pose_estimation`，速度输出唯一发布者为 `wheel_velocity`。
- I4-P1 原冻结报告仍保留，但它缺少真实速度输入；本轮 `i5_timer_220` 和 `i5_release_220` 是一致的有运动补偿输入的新对照基线。两轮均由 bag 起点连续播放 225 秒，使用 0105 fix 地图、新 Deskew、CUDA-NDT、独立 ESKF、global_init 和 observer。

### ESKF 工程修改

| 位置 | 修改 | 依据 |
| --- | --- | --- |
| `src/eskf_node.cpp`, `include/eskf_localizer/eskf_node.hpp` | 所有传感器订阅及初值回调短锁入统一有界队列；独立互斥计算 Callback Group 的 1 ms timer 独占输入处理、IMU 传播和 Replay；移除手写 IMU Worker；ROS 回调组仍以双线程 Executor 调度。 | 接收和计算分离，Replay 只有一个正常写入者；接收回调不竞争滤波 `mutex_`。重定位服务以锁隔离并清除旧 epoch 队列。 |
| `src/adapters/imu_adapter.cpp`, `src/eskf_node.cpp` | `last_output_ns_` 只在 Replay 接纳后由 `confirmCommitted()` 推进；健康和诊断读取 Replay 已提交 IMU Header；Replay 拒绝时恢复 `last_imu_`。 | 输入选择不能冒充滤波传播前沿。 |
| `src/core/delayed_replay.cpp` | `at()` 与事件回放共用 25 ms 分步、50 ms 有界保持传播。 | 查询和提交的数值时间约束一致。 |
| `src/manager/health_monitor.cpp` | `last_good_ns` 和真实观测时间单调递增；初始化不算真实观测。 | 迟到观测不能使健康时间倒退，也不能凭初值进入 TRACKING。 |
| `src/eskf_node.cpp::resetToPose()` | 重定位位姿必须在已提交滤波状态时间起 25 ms 内，并以位姿自身 Header 初始化。 | 拒绝把旧位置赋予新时间；此路径本轮仅编译，尚需专门服务故障注入。 |

长 IMU 缺口没有采用冻结旧状态并改新时间戳的重锚方案；当前 50 ms 后无桥接时仍可能进入不可恢复等待，属于待解决问题，不以本轮无真实长缺口的回放宣称其已修复。VectorNav 桥接、15D 正常数学、Q/R、门控、NDT 120 ms Seed 保护保持不变。

### 同链路短测

正式 `build/install` 的 `eskf_localizer` 原先 `CMAKE_BUILD_TYPE` 为空，`eskf_core` 无 `-O`。第二轮改为 `Release`（实际 `-O3 -DNDEBUG`），同时包含已编译的输入前沿提交修复；运行参数、传感器白名单及 15D 数学未改。因此这是工程整改组合对照，不能把全部性能差值严格归因于编译优化。下表是 Header 约 `1763205603` 的 183 秒窗口最大值；日志分别在 `/home/ltc/flyagle/data/rosbag/loop44/i5_timer_220/` 和 `i5_release_220/`。

| 指标 | 未优化周期计算 | Release 周期计算 |
| --- | ---: | ---: |
| IMU ROS 接收间隔 | 34.606 ms | 9.740 ms |
| IMU 队列等待 | 285.399 ms | 1.236 ms |
| 输入队列峰值 | 267 | 5 |
| Replay 单次最大 | 23.409 ms | 0.374 ms |
| IMU 计算回调最大 | 41.678 ms | 0.468 ms |

Release 225 秒全段：IMU 接收最大 12.25 ms，输入队列等待最大 3.443 ms，队列峰值 8，零丢弃；Replay 最大 0.563 ms；LiDAR 累计接纳 4237 次、拒绝 1 次，未出现 LOST 或 `STALE_SEED`。未优化对照在 183 秒发生一次 `STALE_SEED`（139.274 ms > 120 ms），保护正常触发。两轮原始 Bosch Header 最大约 6.21 ms，表明所见长接收/队列延迟不是原始消息时间缺口。Release 轨迹 2 Hz 采样在 183–190 秒最大相邻位移 3.65 m/0.504 s，约 7.23 m/s，与实时轮速相符；没有由时间重锚造成的跳时。NDT 仅在超限时记录 Seed 年龄，故没有正常 Seed 年龄分布，本轮不得宣称其精确最大值。

Release 已在正式 `build/install` 编译，`colcon test-result` 为 2 个测试目标、0 error、0 failure、0 skipped。最新重定位检查在 225 秒回放之后编译通过；正常服务调用与异常时间故障注入仍待验证。随后按用户追加要求完成了 917.804 秒全包，完整记录见 `/home/ltc/flyagle/data/rosbag/loop44/i5_full_917/REPORT.md`。单一周期计算组在全包中未出现传播积压；全段峰值输入等待 2.729 ms、Replay 1.434 ms、零输入丢弃、零 LOST、零 Seed 超龄。发生过 27.728 ms 的合并 IMU 接收间隔峰值，但该窗口队列等待 1.177 ms、Header 流连续，未形成传播 backlog。

全包低频轨迹里最大约 35 m/0.5 s 位移已用同 Header 的原始 bag 交叉核验：Kistler 约 67.4 m/s、EAV25 轮速约 219–221 rad/s，ESKF 约 69 m/s，且连续多个采样同向变化，因此是 bag 中实际高速段，不是状态跳变或改写时间戳。I4-P1 的 18,203 次 LiDAR 提交与本轮 18,025 次差异主要受初始化 Header 晚约 9.86 秒影响；本轮拒绝计数稳定为 40，不能直接把总数差当作算法退化。

当前最简方案为保留单一周期计算组、不恢复手写 Worker；再次出现计算积压时先核对优化构建和具体 Replay 耗时，再考虑统一 Worker。仍待后续：fallback 关闭和真实长缺口后恢复故障注入、重定位服务时间边界故障注入、生产 EKF 在同一新 Deskew 链路上的严格对照、DDS 逐包/OS 线程调度跟踪。本轮未 commit、未 push。
