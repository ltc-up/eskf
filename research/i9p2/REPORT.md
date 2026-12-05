# Phase I9-P2 闭环审计与启动验证报告

日期：2026-12-05
ESKF 仓库：`/home/ltc/flyagle/eskf_localizer`
I9 源码检查点：`ecc1f2dc4531d910e1a23a1668afb174d2c7c635` (`I9: make startup initialization time-explicit and self-activating`)
父工程基线：I8-P4 `f84e874`；I9 已在上述独立提交中落地。
地图：`/home/ltc/flyagle/data/map_data/map_1224.pcd`，SHA256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`。

## 结论

本轮在系统 `REPLAY` tmux 会话中按发车流程启动了 Loop8 A（`legacy_fixed`）：单播放器从 bag 起点运行，约3秒时从包内生产EKF读取 map→base_link 初值，以一次 `ros2 topic pub --once` 发到 `/initialpose3d`，随后仅调用一次 `/trigger_node`；没有启动 `global_init`，也没有播放历史生产EKF/NDT输出。I9 接受初值并完成历史重传播，激活成功。

测试未形成有效真实点云闭环：本机 NVIDIA 内核模块与用户态库版本不一致，CUDA Deskew 每帧失败，NDT未产生有效融合。ESKF因没有第一条有效位置观测而进入 DEGRADED/LOST。A、R1、R5完整赛道定位对照、首次弯道失效根因和实时性验收均未完成；不得据此判定A定位发散或淘汰R1/R5。

## 版本、工作区和安装审计

- 外部 ESKF 仓库在 `codex/i8p3-lidar-validation`，HEAD 为 `ecc1f2d`，工作树干净，未 push。
- 父工程 `/home/ltc/flyagle/auto-eagle` 位于 `eskf_test` 分支，原有多处已修改文件及未跟踪内容保持原样。本轮没有触碰父工作区。
- 回放使用 `/home/ltc/flyagle/auto-eagle/install` overlay；`eskf_localizer` 与 `lidar_ndt` 包前缀分别解析至其对应 install 目录。ESKF安装文件时间为 2026-12-04，和I9 Release同步记录相符。
- I9 Release构建及107个单元测试在前一轮已通过，依据 `/media/ltc/新加卷/autoeagle/phase_i9_startup_refactor_2026-12-04/report/06_final_summary_and_startup.md`。本轮没有源码修改，因此没有重复构建或重复测试。当前失败发生于主机CUDA驱动/库环境，不能由单测覆盖。

## 本轮 tmux 发车启动记录

回放脚本：`scripts/run_loop8_startline_full.py`；脚本副本也存于本报告归档目录。实验目录 `replays/A_startline_full_loop8_retry2` 保存完整配置快照、日志和部分MCAP。使用单个 `ros2 bag play` 从 Loop8 bag 起点按 rate=1 连续播放，输入白名单包含Bosch/VectorNav、Kistler、EAV26 Wheel和三路LiDAR；排除了生产定位输出。`use_sim_time=true`，CUDA-NDT/Deskew配置及原始地图未改变。

- 地图与NDT/Deskew配置SHA256写入该回放 `manifest.txt`；配置为A `legacy_fixed`，启用 `lidar.atomic_input` 与诊断，NDT启用原子匹配发布。
- `/initialpose3d` 的唯一消息来自bag中约3秒处的生产EKF位姿，消息在当前仿真 `/clock` 下发布：位置约 `(-12.1050, -133.8979, -1.4846) m`。发布内容、来源Header和Publisher输出保存在 `initial_pose.txt` 与 `initial_pose_publish.log`。
- ESKF日志：`ESKF_INITIALIZED pose_header_ns=1791995942826313601 state_stamp_ns=1791995945912956000 pose_age_ms=3086.6 repropagated=1 aligned=0 seed=wheel seed_vx=0.00`。Wheel作为有效纵向速度回退来源，Kistler在该次启动被报告INVALID；没有伪造速度。一次trigger调用返回 `publication enabled`。
- 约60秒后由操作者中止回放。部分MCAP记录约66秒，但匹配、NDT位姿、LiDAR观测三个话题均为0条。Odometry 5211条（约100Hz），Seed 5346条（约100Hz）；这是传播/输出频率，不代表定位健康或匹配融合。
- ESKF状态在初始化后因没有首个位置观测进入 DEGRADED，再进入 LOST；日志持续报告 `WAIT_FIRST_POSITION`。NDT统计反复为 `Fusion cnt: 0`，约137次周期统计。Deskew记录1151次错误：`cudaGetDeviceCount: forward compatibility was attempted on non supported HW`。

### 当前CUDA主机阻断证据

`/proc/driver/nvidia/version` 报告内核模块 `580.178.04`；系统动态库/`nvidia-smi` 报告 NVML `580.196.07`，`nvidia-smi` 明确返回 `Failed to initialize NVML: Driver/library version mismatch`。因此当前用户态CUDA运行时无法与已加载内核模块建立可用设备上下文。I9-P1归档中的2026-12-04 Deskew日志曾成功初始化CUDA并达到约0.9–1.0ms处理时间，表明本轮错误是当前主机驱动环境变化/不匹配证据，而不是把该报错归咎于Loop8数据或I9滤波策略。没有尝试卸载/重载驱动或重启宿主机。

## 上一轮 231米轨迹分歧复核

旧分析脚本比较同一 map 坐标系下的输出 `kinematic_state` 与原始bag中生产EKF `kinematic_state`，仅计算XY欧氏差，并按 `header.stamp` 最近邻配对。为避免扫描整个126GB包，本轮用MCAP索引seek到对应区间并复算：

- 原始参考在窗口内6700条，闭环输出6614条，时间最近邻绝对差P50/P95/max为1.83/4.10/4.75ms。
- XY分歧 mean=231.471m、P95=668.875m、max=674.070m（Header约1149.933s）。因此该统计确实反映两条记录轨迹的大幅分歧，未发现毫秒级时间错配足以解释该量级差异。生产EKF只是工程参考，不是真值，数值不能解释为绝对定位误差。
- 首次超过10/50/100m的时刻分别约1099.750/1111.000/1118.462s。旧运行状态在1091.825s进入LOST，1095.180s回到TRACKING；第一条协方差哨兵无效观测发生在1102.643s。因此明显分歧在该批协方差无效观测之前已开始，不能把后续INVALID观测当作分歧起因。旧运行从1088s赛道中途初始化，不满足本轮从发车连续运行规范。
- 现有证据没有把最初的偏差增长归因于ESKF传播、NDT错误分支、Seed/Deskew反馈或参考轨迹本身。它确认了失败现象及先后顺序，没有确认定位误差的物理根因。

## 1197条LiDAR观测生命周期闭合

旧MCAP中 `/localization/lidar_match` 与 `/localization/eskf/lidar_observation` 各1197条；两边观测ID均为1–1197且唯一，集合完全相同。逐帧诊断原因合计如下：

| 结果 | 数量 | 含义 |
|---|---:|---|
| `ACCEPT` | 115 | 完成观测更新 |
| `PHYSICAL_GATE` | 91 | 物理残差保护拒绝 |
| `NIS_GATE` | 89 | 参考NIS门控拒绝 |
| `UPDATE_DOMAIN` | 2 | 更新域失败 |
| `INVALID / COVARIANCE_DIAGONAL_INVALID` | 900 | 未进入历史先验线性化；输入位姿协方差对角线为100哨兵值（其中890条精确为100，另10条为100以上的同类哨兵/异常值） |
| **总计** | **1197** | **全部有唯一ID和分类原因** |

旧汇总只检查 `acceptance_reason` 字段，因此漏掉900条INVALID消息：这类消息在更新线性化之前返回，原因写在DiagnosticStatus的`message`和`quality_reason`，字段中没有`acceptance_reason`。诊断Level 0对应115条ACCEPT，不能拿Level直接代替完整生命周期。质量字段中fitness缺失，native score可用；本结果不代表score能判别全局正确匹配。

## I9状态、Seed和正式输出的源码语义

源码核查位置：`src/manager/state_machine.cpp` 的 `activation/state/trackingState`，`src/eskf_node.cpp` 的 `createServices/tryActivate/onImu`，`src/adapters/output_adapter.cpp` 的 `publishSeed/publishCandidate`。

- 激活时必须已初始化、IMU新鲜、Kistler或Wheel至少一个速度源新鲜、滤波状态有限且状态为INITIALIZED/TRACKING。请求会持久保留，条件满足时自动激活；本轮显式发起一次请求并即时成功。
- 激活后，健康状态由定位观测新鲜度与IMU传播健康聚合。速度不再是持续Tracking状态的单独健康聚合项，但激活时仍必须有新鲜Kistler/Wheel；健康诊断继续报告vx/vy来源与有效性。故速度短时丢失不会仅凭速度项使总体状态降级。
- Seed发布与正式发布分离：初始化后每个可用IMU时刻可发布内部Seed，不受正式输出开关门控；这有利于NDT内部启动/延续，但必须与对外定位输出区分。
- `state_machine.cpp` 在首个位置更新缺失达到1秒标DEGRADED、3秒标LOST；有过位置更新时也按最近一次被接受的位置事件超时。实际旧回放在LOST状态仍记录约100Hz Odometry，说明“消息持续发布”不能解释为健康。当前 `formal_100hz` 分支在 `onImu` 对初始化后的估计持续调用 `publishEstimate`，而此调用不受 `publishing_enabled_` 控制；本轮trigger在输出开始前已打开，故未验证trigger=false或LOST时下游订阅者是否应继续消费正式流。该准入/健康语义应在恢复硬件后进行小型专门验证，不据此改动用户冻结的100Hz架构。

## 配置、测试与候选状态

- 已记录A候选快照 `configs/A_legacy.yaml` 与此次实际 `replays/A_startline_full_loop8_retry2/eskf_config.yaml`。地图、NDT和Deskew均沿用已核实版本。
- R1、R5候选快照保存在 `configs/`，但本轮没有运行它们。A本次仅验证发车初始化/激活链路，没有进入LiDAR闭环，不作为A性能结果。
- 不对R1/R5进行候选保留或淘汰；不报告定位精度、匹配错误风险或闭环实时性结论。
- 新归档不包含原始bag或地图副本；保留部分MCAP、配置、启动日志和CUDA错误。其PlotJuggler可查看初始化、Seed、Odometry、状态、IMU/速度输入；没有本轮LiDAR匹配数据可供对照。

## 后续重跑前置条件与尚未解决事项

1. 修复或协调主机NVIDIA用户态库与内核模块版本，使`nvidia-smi`及CUDA设备枚举恢复正常；不要通过关闭Deskew或切换CPU伪装成目标CUDA闭环。
2. 在相同REPLAY tmux入口重跑A发车基线，先确认原子匹配、NDT位姿、LiDAR诊断持续出现且融合计数大于0，再运行完整赛道及问题窗口恢复段。
3. 只有A满足有效闭环后，才按相同连续发车流程运行R1和R5。
4. 重新审计有效匹配与状态输出时序，定位旧分歧最初增长是在ESKF预测先偏、NDT pose先偏还是反馈支路改变之后。生产EKF不作为绝对真值。

本轮没有关闭任何健康检查，没有扩大门控，没有更改IMU Q、Kistler R、15D ESKF、速度融合或鲁棒降权实现。
