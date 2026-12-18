# I10-P5 高速动态定位与真实错误 Seed 恢复能力

日期：2026-12-06  
代码基线：I10-P4 `dc22c1a`，分支 `codex/i10p3-state-information`。  
主候选：H1 = CUDA-NDT + `calibrated_fixed` 15D ESKF，XYZ 方差均为 0.25 m²、姿态标准差均为 1°，hard gate；GNSS 不在线融合。  
归档：`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p5_high_speed_recovery_2026-12-06/`。

## 阶段结论

本轮完成一次从 Loop8 原始回放起点开始、单播放器、单次初始化/激活的完整 H1 运行。它覆盖 2467.520 s 全袋范围，最高速度 30.46 m/s，因此建立了当前 calibrated-fixed 配置的真实高速闭环基线。有效赛道回放期间 ESKF 保持 TRACKING，直到输入流结束；bag EOF 后 IMU/Kistler/LiDAR 转 stale，随后状态转 DEGRADED、LOST。该 EOF 后失效是输入超时行为，不能据此认定高速赛道内发散。

与生产 EKF 的 Header 对齐轨迹在高速弯道代理窗口内横向差 P95/P99 为 0.211/0.267 m，但生产轨迹不是独立真值，且二者初始化、配准与滤波配置并非单变量差异；只能说明本次工程轨迹相对接近。没有完成独立绝对定位误差验证，也没有重复 H1 运行来评估重现性。

在六个真实固定 Scan/ROI/Seed 样本上，small_gicp OMP4 均报告收敛，但相对记录的 CUDA-NDT 位姿差异为 0.44–1.29 m、姿态差异最高 6.23°。这显示真实输入下前端结果对算法敏感，不证明任何一方正确。FAR CUDA-GICP 固定样本复算未完成，故真实错误 Seed 恢复能力尚无结论。本阶段不晋级 GICP、不调整滤波参数，也不作生产 GO。

## H1 运行条件及接线

实际运行使用 Loop8 `/media/ltc/T7/loop8_loc`、地图 `/home/ltc/flyagle/data/map_data/map_1224.pcd`（SHA-256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`）、G0 CUDA-NDT、Loop8 Deskew 与 ESKF 自身 seed。单播放器从 offset 0 起，以 1× 播放原始传感器白名单；offset 3 s 读取 bag 中原生产 EKF 的起点 pose，仅向 `/initialpose3d` 发布一次；初始化日志显示 pose age 3066.5 ms、历史重传播完成、seed 源 wheel。随后只调用一次持久 `/trigger_node` 请求，没有启动 global_init，也没有中途重置。

本次确认 `eskf_localizer` 实际解析到 P4 外部 overlay，`lidar_ndt` 解析到 P5 外部前端 overlay；ROS 参数 `publish_atomic_match=True`，原子话题类型为 `eskf_localizer/msg/LidarMatch`。MCAP 录制在单播放器结束后 flush 完成。GNSS 全程仅记录用于离线检查，没有进入在线融合。启动日志有起步前 observer 尚未就绪的提示，不影响 ESKF 初始化及有效比赛段运行。

## 高速闭环与轨迹对照

正式 Odometry 245,600 条，中位输出频率 99.81 Hz，Header 间隔 P50/P99 为 10.019/15.029 ms；H1 速度 P50/P95/P99/max 为 14.44/24.81/29.93/30.46 m/s，覆盖 >25 m/s 工况。生产 EKF 输出 246,740 条；最近 Header 配对覆盖率 100%，最近差 P95/max 为 4.09/7.22 ms。

速度分箱使用生产 EKF 轨迹的公共参考速度与切向：

| 生产轨迹速度 | 样本数 | 相对横向差 P95/P99 | XY 差 P95/P99 |
|---|---:|---:|---:|
| 10–20 m/s | 107,428 | 0.164 / 0.355 m | 0.289 / 0.505 m |
| 20–25 m/s | 28,609 | 0.162 / 0.203 m | 0.325 / 0.467 m |
| 25–30 m/s | 9,416 | 0.208 / 0.274 m | 0.389 / 0.463 m |
| >30 m/s | 2,484 | 0.119 / 0.208 m | 0.368 / 0.404 m |
| 高速弯道代理* | 1,971 | 0.211 / 0.267 m | 0.407 / 0.488 m |

*代理定义：生产轨迹速度 >=25 m/s 且有限差分曲率绝对值 >=0.005 1/m（半径 <=200 m）。它不是项目官方参考线，也不等同真实弯道/真值。高速全体和代理弯道均没有支持 H1 绝对更准的独立参考。原始 Loop8 比较为系统级比较，生产 EKF 仅作工程轨迹参照。

全移动样本 H1 相对生产轨迹横向差 RMS 0.099 m、P95/P99 绝对值 0.166/0.357 m；XY 差（含静止样本）P95/P99 0.422/1.062 m。静止段有限差分方向不稳定，故不对静止样本报告切向分量。多圈一致性未单独计算。

## 观测生命周期、配准质量及 Seed

原子匹配与逐帧观测诊断各 48,972 条，唯一 observation ID 48,972 个，重复 ID 为 0，逐 Header 恰好对应一条诊断。最终决定为 48,968 ACCEPT，4 INVALID_MATCH_OR_METADATA；4 个候选匹配终止为 MAX_ITERATIONS，且对应诊断拒绝。NIS 只对接纳样本：P50/P95/P99/max=0.137/0.951/2.665/22.415。原始位置创新模长 P50/P95/P99/max=0.141/0.403/0.548/1.307 m，姿态创新模长=0.00282/0.01246/0.02455/0.08397 rad；Header 时刻纯 Joseph 位置修正模长=0.00431/0.01373/0.02713/1.298 m。这里没有把 Replay frontier 变化当 Joseph 修正。

匹配器统计 48,968 converged，4 MAX_ITERATIONS；原子消息 `matcher_valid` 字段均为 true，但诊断最终将这 4 帧归为 INVALID_MATCH_OR_METADATA，故不能以单字段等价融合成功。观测诊断内部质量状态 48,968 帧标注 DEGRADED，是质量信息缺失的质量等级，与 ROS ESKF 健康日志在有效赛段的 TRACKING 不同。所有 48,968 个有效匹配质量标签显示 DEGRADED，含义是现有质量评估字段不足，不是 ESKF health state。PCL Fitness 配置启用且每帧有返回值，但 48,972 帧中 802 帧 `pcl_fit_score_complete=0`，仅 48,170 帧完整。native score 缺少跨后端统一量纲语义。因此本轮不使用 Fitness/native score 判定全局正确性或拟合新阈值。

全程产生 20 个异常/大修正 capture event（event index 行 5,975，单事件包含预触发/后触发多帧）；快照异步队列丢帧数 0，快照约 12 GiB，触发前 10 s、触发后 5 s。每帧索引包含物理 frame ID、scan Header、实际输入 seed（及 seed Header）、匹配输出、地图版本、ROI 点数/FNV64 点集哈希、活动区域及 Scan/ROI 路径。复配前端可用原始固定 Scan/ROI/Seed，而不是以最近发布 Seed 代替实际输入。

## 真实固定输入前端对照

在触发帧 13209、13734、22718、23166、41388、47400 上，复用原快照中的同 Scan、同 ROI、同 ESKF seed，small_gicp OMP4 均 `OPTIMIZER_CONVERGED`。相对本次闭环同 Header CUDA-NDT 位姿的平移差依次为 0.442、0.692、1.290、0.931、1.151、0.689 m；姿态差为 1.95、6.23、2.93、3.44、2.42、0.43°。单帧 CPU 求解耗时 17.2–31.9 ms（另加输入预处理）；这只是六帧样本，不可作为 P95/P99 实时性结论。匹配分歧不能判断错配方向，且没有真实漂移 seed 被证实为错误分支的参考标签；P5 真实错误 Seed 恢复实验因此未完成。

尝试使用相同 harness 对 FAR CUDA-GICP 初始化固定快照时未获得有效输出，因此不报告 G2 性能或恢复能力，也不将其解释为算法失败。CUDA runtime 预检成功（CUDA 12.8，1 device）；完整 H1 CUDA-NDT 已运行，故该未完成属于离线 harness/目标初始化路径问题，尚待查明。

## 实时性与运行可靠性

CUDA-NDT 运行时 profiler 48,972 行。匹配耗时 P50/P95/P99/max=1.392/2.367/4.290/7.191 ms，0 帧超过 50 ms；预处理 P50/P95/P99/max=2.003/2.755/3.078/5.819 ms。profile 中输入间隔中位约 50 ms、P99 50.10 ms、max 150.09 ms；处理完成间隔 P50 50.03 ms、P99 63.39 ms、max 148.29 ms，队列丢帧累计为 0。故本次无堆积/丢帧，匹配核心低于 50 ms，但处理回调长间隔偶有高于 50 ms，尚不能只凭核心计时断言完整前端严格实时。ESKF 输出 P99 15.0 ms（输出周期），但缺少可信的单次更新、DelayedReplay、端到端计算长尾拆分；没有完整 CPU/GPU 资源百分位审计。

EOF 后不再有原始传感器数据，传感器超时让状态于 replay 时钟约 offset 2457.5 s 进入 DEGRADED、约 offset 2459.5 s 进入 LOST。运动数据末尾仍保持 TRACKING，随后 12 s 左右的尾部是输入停止后的状态超时，应在使用数据时剔除。关闭时 ahRS 节点需要 SIGKILL 才退出，为进程 teardown 事项，与运行期间结果分开记录。

## GNSS与姿态耦合边界

继承 Loop8 既有 GNSS 审计；本轮未重做协议解码。原始 VectorNav GPS/GPS2 枚举值只按字面统计，未把数值 8 假设成 RTK Fixed。INS 原始模式值有多种状态且存在区段覆盖变化，天线杆臂/独立姿态参考不足以支持本轮绝对真值声明。H1 使用三维姿态/速度状态，生产 EKF 为独立工程系统；本轮没有完成 P3/P4 姿态污染路径的定量分解或高动态独立姿态误差分析。

## P4继承结论

P4 A1 的精确 XYZ+map-yaw 部分观测改变了门控集合并更早进入 LOST，不晋级。A2 Roll/Pitch σ=3° 在干预期内减弱部分异常姿态和横向速度响应，但干预于 450 s 结束，随后 453.015/460.430 s 发生 LOST；不能证明状态精度、持续可靠性或闭环收益。A2 仅保留作条件离线验证候选，不进入本轮 H1 配置。

## 代码、测试及归档

P5 仅新增默认关闭的异步研究 Scan/ROI 快照采集及数据分析/复配准工具；默认定位数学和参数无变化。正式 Run 使用的 P5 Release 前端 overlay 已成功构建安装；5/5 CTest 通过，测试记录在归档 `logs/frontend_test.log`。P5 Python 脚本语法用 AST 无写入检查通过。H1 MCAP、点云快照、CSV、profile、宿主机资源日志、配置和工具运行清单在归档中；未复制原始 bag 或全局地图。

需要报告限制：实验过程中 `/dev/nvme0n1p5` 根卷和 `/dev/nvme0n1p2` 外置 NTFS 卷均变为只读（`errors=remount-ro`/`ntfs3 ro`）。归档主体（约 1.8 GiB MCAP、约 12 GiB Scan/ROI）和已生成 JSON/CSV 已落盘，但无法再将本结果文档写回外置卷，也无法在当前挂载状态写入研究仓库或执行 Git commit。没有尝试重挂载、修复或覆盖数据。报告副本目前在 `/tmp/I10P5_RESULTS.md`，应在文件系统恢复读写后提交入库并同步到归档。父工程的既有改动保持未触碰。

## 阶段门禁

- 当前 H1 G0 calibrated-fixed 高速完整闭环：**GO 作为研究基线**；一轮有效，不代表重复性/生产通过。
- small_gicp G1：**Conditional / 不晋级闭环**；存在真实帧分歧与约 17–32 ms 单帧求解，但无独立正确性证据，也未完成错误 Seed 恢复。
- FAR CUDA-GICP G2：**未验收**；固定快照有效结果缺失。
- ESKF 对生产 EKF：**只作工程相对轨迹比较，绝对定位提升未证实**。
- 生产准入：**NO-GO / 未验证**；未完成重复 H1、高速绝对参考、真实错配恢复、全端到端延迟拆分，且大容量外置卷当前只读。

下一步仅在存储恢复后完成轻量报告/分析脚本的 Git 提交，并视数据价值决定是否修复 G2 harness 和进行一次 H1 重复运行。不得将本轮的 NDT-GICP 分歧包装成定位收益。
