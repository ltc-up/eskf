# 复现与交接

主实验根目录为 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA81_RC。FA81 是初版 c375cc0 的独立归档，含 before.txt 原版探针、Loop7 首次中止记录及其余三包。最终结论使用 FA81_RC。所有命令在本机 Bash 执行。单工作树，不在生产仓启动或修改。需要 Jazzy、四个固定消息包、历史生产节点与地图、原包、T7、FA57/68/69/70/78/79/80 数据，以及可用的 unshare 用户与网络命名空间。

## 版本与构建

- 起点 f4df749。c375cc0 拆出 Radar 交接实现，分离方向恢复并限制视野。9f4ce38 回归使用无平面解的真实失效事件。ceb5d20 保留空拟合撤销并增加诊断告警。b681018 优化重放。0122934 归档三份参数，不改变节点默认值。后续文档与证据不改变已验二进制。
- 构建器按提交和依赖指纹选择外置安装路径。以 b681018 的 build.log、verify.log、launch_ready 为准。检查 CMAKE_BUILD_TYPE=Release 和 ESKF_OVERLAY_OK。测试单独链接相同 Release 静态库，测试翻译单元用 -O1，运行在私有网络内。缓存命中如无 build= 行，可从同提交原始构建日志取该行，须确认对应外置 scratch 仍为同一编译结果。
- bootstrap.sh 已验证可生成新目录。执行前检查 git status，保持研究树整洁。用源码相同的文档后继提交重建时，安装目录名会变化。

```bash
set -eo pipefail
cd ~/flyagle/eskf_localizer
git status -sb
git log -1 --oneline
B=/media/ltc/新加卷/autoeagle/eskf_build
E=/media/ltc/新加卷/autoeagle/eskf_data/experiments
"$B/eskf-workspace" preflight
W=$(bash "$E/FA81_RC/bootstrap.sh")
cd "$W"
bash build.sh
bash regress.sh
grep 'PASSED' test_*.log
(cd release/frozen && bash batch && bash stress_batch && bash equivalence)
(cd release/frozen && python3 burst.py && bash fault_run burst burst)
for k in sim_normal sim_fault loop44 loop7; do
  bash suite.sh "$k"
  bash post.sh "$k"
done
bash epoch.sh
bash summarize.sh
```

suite.sh 读取原始传感器，以 1× /clock 在独立网络命名空间运行定位节点组。循环中的默认调用为顺序复验。loop7 原始盘为 /media/ltc/T7/loop7_loc。外置场景目录有 NDT 参数、地图路径、TF 和激活脚本。各工况实际 YAML 在 run_full 或 ros_full 下。仅记录旁路，无执行器。历史启动器原本一见 LOST 即停止，Loop7 改为保留记录观察恢复，时钟倒退仍停止，节点自身保护不变。运行时实际查询参数写入工况名.log。观察者使用 FA69_ASTRA_REVIEW_20261228/causal_observer/paired_observer_causal，源码、构建脚本和依赖也在该目录。

本轮并发矩阵为 taskset -c 0-5,16-21 bash suite.sh loop7，另一个终端 bash matrix.sh 启动 6–11 和 22–27 的 Loop44、12–15 和 28–31 的两包 SIM 以及 pidstat。冻结、回归和初版部分回放并行，不能把差异归因于某个单独进程。solo/start.sh 在主 SIM 故障包结束后重放相同正常包，独占该实验 CPU 集中的定位任务，主机仍有其他进程。load/start.sh 的 Loop44 前 245 秒只允许 3 个物理核及其 SMT，恢复播放约 135 秒后启动 3 个单线程矩阵乘法任务 90 秒。额外负载在私有命名空间运行，原 50 ms 限制不变。使用同一输入和参数不保证 ROS 调度逐帧相同。独立核组重测和额外负载需在新目录单独调用，避免与已有输出重名。

## 证据与边界

- release/frozen 复用 FA80 已冻结的 CDR、回调时间和历史 NDT。l44 及缺帧流的 Bosch 超时改回在线 30 ms。冻结流在队列处理后统计回调路径，不含 DDS 等待，perf 每行 7 个 int64，依次为接收时间、物理 Header、输入编号、分派和排队处理总 ns、ingest 次数、重演事件数、ingest 累计 ns。通过链接器 wrap 计时。线上日志仅在超阈时报告 replay_max_ms，不能用它构造完整分布。ledger 为 9 个 int64 和 14 个 double。states 是两个 int64、6 个偏置和 225 个协方差 double。harness.cpp 和 stress.cpp 是记录口径的依据。
- 120、350、1500 ms 四云缺失从 70、160、175、908 s 开始。stress 在 70、185、300、410 s 停 Bosch 各 1 s，350 s 陀螺 NaN 持续 1 s，155–159 s 隔 100 ms 缺云，162 和 170 s 各 1 s 改多普勒为散乱值和 8 m/s 常数，182 和 606 s 各停 Kistler 2 s。组合流存在前一故障残留。burst.py 在 67–77、154–180、201–215 s 把 Kistler、地图及四云接收推到下个 60 ms 边界。物理 Header 不变。冻结输入没有重新配准。
- 审查 injections.csv、audit.log、performance.csv、release/frozen/eq.log、epoch.log 和各 test_*.log。previous 对 reference 是唯一只改重放实现的比较。其他 c375cc0 对 b681018 比较同时含功能改变，接收顺序也有差异。外置 variants.py 仅用于消融。不要把 Blind 首次复合缩放错误当成功或有效对照。
- 四个 *_analysis 目录提供 comparison.mcap 和 comparison.xml。使用 PlotJuggler ROS 2 读取器，先开 MCAP 再加载布局。已检查全部消息 CRC 和主题引用，未验证桌面版本的等比例锁轴。review.png 为后轴等比例总图和分窗，Loop44 另有 Hook、Rest 等图。时间从 bag 首消息起算，局部图减各轨迹自己的入口并投影到共同轴，单位 mm。SIM 用 GT 方向，实车用生产参考方向。Loop7 的 FA79/80 和 Base15 标记 frozen，只在共同覆盖段比较。Base15 指历史 A 组 15D，不是裸惯导。Production 在仿真和 Loop7 是历史生产 EKF 15 槽重放，Loop44 为历史生产轨迹。仅 SIM 有 GT。
- /compare 下用 PointStamped 三通道作图。D、Raw、Observer、NDT 轨迹单位 m。body_velocity 为体轴 m/s，attitude 为 yaw/pitch/roll rad，pose_variances 为 Raw XYZ m²。frozen_bax_bay_bgz 来自冻结回调。sources 为 vx、vy、IMU，0 未报告或不可用，1 Wheel，2 Kistler，3 Radar，4 Bosch，5 VectorNav。r、k、w_input 为历史换点输入，非逐事件融合决定。map_dim_info_nis 为维数、最小方向信息比例及 NIS，axis_information 为前向和横向信息比例。health 为整体等级、累计丢弃和侧速有效位。consumed 表示是否出现在 checked 和 Observer 唯一 Header 集合。age_ms 为录包侧最新 /clock 减 Header，受消息交错影响可短暂为负。timing.json 分位顺序为 P50、P95、P99、最大。Observer Join 计数和定时器发布覆盖分开看。

补充独立故障实验在 release/frozen 下运行 python3 loss.py 后执行 bash loss_run lateral lateral，回根目录执行 python3 loss_score.py。交接附图执行 python3 reliability.py。主实验全部结束后使用 bash finish.sh 汇总并校验。若只重跑顺序四包，summary.py 中 pidstat 统计需额外执行矩阵采样，未采样时可单独运行 metrics.py、audit.py、compare_load.py 和 tables.py。外置 FA81_review.zip 含文档、参数、四组对照 MCAP/XML、评审图、主要 CSV 和时效统计。运行依赖与原始录包仍保留在本机。
