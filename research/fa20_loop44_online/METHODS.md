# FA20 复算与证据说明

分析只读同一次 Loop44 回放，所有新结果保存在当前归档。主仓库提交与主机见 identities，补丁见 candidate.patch，已通过的 Predict20 合成检查沿用 predict/README.md。工作区原有差异见 before.diff 和 status.before。现场指令以 command2 到 command10 及 commands-final、pane 日志交叉核对。command7 是 %8 的模式切换记录，%7 实际执行 receipt.py，命令为 source ./env.bash 后 python3 receipt.py --ros-args -p use_sim_time:=true。%8 原生初始化成功后停止辅助进程，再切换模式。整车开发目录只读。临时测量副本用工程链接参数构建，见 instrument.py、timing.hpp、observer/build.sh 与 log.inc。与正式优化二进制的耗时不可直接互换。

## 复算

在同级新分析目录使用原始文件只读链接，避免覆盖已归档结果。下方 U 为本归档目录，F 为同级 fa17_autoeagle_main_loop44.jc4ccDGK。需要 ROS Jazzy、Python mcap、numpy、scipy、matplotlib。

```bash
source /opt/ros/jazzy/setup.bash
export OPENBLAS_NUM_THREADS=1
mkdir kin observer
cp "$U"/*.py "$U"/{windows,lap_selection}.json .
cp "$U"/kin/audit.py kin/
ln -s "$U"/{ndt_capture,ndt_logs,event_trace.csv,gain.csv,timing.csv,receipt.csv,seed_trace.csv} .
ln -s "$U"/observer/ticks.txt observer/
python3 times.py
python3 decode.py
python3 score.py
python3 phase.py
python3 kin/audit.py
python3 check_kin.py
python3 obs_eval.py
python3 sync.py
python3 runtime_readout.py
python3 linkage.py
for scope in selected all-usable
do
  python3 gps.py "$F" "$HOME/flyagle/data/rosbag/loop44/loop44_0.db3" "$F/gps44.csv" "$F/vectornav_raw.npz" --laps lap_selection.json --lap-scope "$scope"
done
python3 figures.py
```

## 数据契约

- A 是正式 10 ms 桶触发的首个有效当前状态，保留实际 frontier Header。Seed 有独立门控，要求 frontier 等于 selected IMU。B 取历史后验插值或传播到固定槽，C20、C50 用同批选中 IMU 和对应后验推进两份 OutputPredictor，只在覆盖后查询同一槽。采用 AB4 的三个零附加等待流。按 slot、selected IMU、frontier、epoch 交集及唯一 MCAP Header 统计，未拿 A 的非均匀节拍充当 B。候选协方差不可用，严禁反馈。
- timing.csv 九列为流号、Header、steady 起止、ROS now、所选 IMU、frontier、输入 epoch 和附加字段。流 11/12 记录 Bosch/VN 接收，13 包含主推进与相关输出，14 包含整个 AB4 调度，0/2/4 为 B/C20/C50 发布调用，20/22/24 为其外层含 ROS 时钟，15/16 为正式输出与 Seed。13 和 14 的首时间差用于调度分析。receipt.csv 依次为流号、Header、Linux 单调时钟及 ROS 时钟。跨进程同主机 monotonic 包含 DDS、执行器与 Python 调度。ROS 时钟 1 kHz 异步分发，不用它测微秒。B 先发，C20、C50 后发，差值含顺序开销。未做关闭 AB4 的反事实重播，不能把调度总耗时等同单个预测器增量。PlotJuggler 文件按传感器 Header 重排，保留原 ROS 序列化内容，实际接收时间以原包与 receipt 为准。
- score.py、phase.py 沿用 FA19 算法。20 ms 网格用相邻三点中点到弦的法向距离，法向固定为 B 的弦法向。积分去曲率。频带 RMS 比与互谱相位分列，能量、相干性不足的相位留空。5–20 Hz 功率比为 spectra.csv 对应 RMS 比的平方。相位不可转述为固定延迟。fast_turn 为 vx>30 m/s 且平滑角速率绝对值>0.08 rad/s。segments.csv 列出 B 距 GPS1 大于 1 m、间隔不超过 0.3 s 且连续至少 3 个 G1 历元的探索性路段。
- GPS 继承 FA17 对齐、G0/G1 一致性筛选和固定圈，GPS1 Header 减 75 ms，杆臂 [3.247,0,0.583] m。A、B、C20、C50、NDT、历史生产 EKF 取共同有效历元。正纵向朝前，正横向朝左。高速弯与直道沿用 FA17 的速度≥25 m/s、绝对航向率≥0.10 或 <0.04 rad/s，制动 a<−2 m/s²。recent_top1pct 为有效非 IMU 事件净修正前 1% 后 100 ms。GPS 工程参考不提供独立姿态真值。
- kin/audit.py 在每个实际 frontier 以位置增量减速度梯形积分，按事件归属，再映射到 A 同一时刻同一位置版本，重采样到 10 ms。跨区间按中点航向分解，保留符号。IMU 到 base_link 用 [1.465,0.172,0.0403] m 和转动速度。K0/K1 为联合更新增益列乘对应创新，按物理 Header 取一次。K_frontier_minus_direct 包含传播、修订与数值差。LIDAR_replay 是延迟 NDT 及其后续重传播的净效应，无法进一步唯一分配。lever_yaw 和 lever_tilt 表示旋转换点的运动学差，未独立估算滤波器内部姿态耦合。share 为各项与总残差内积除以总平方，可负，勿相加各分量 P95。check_kin 的 NDT 桶用 [起点,终点) 内出现的 LiDAR frontier，作时序关联。K 创新相关只作线索。
- Observer 的原生 tick 是观测代理，未启动控制器。aligned 取正式 Header，影子离线插值；tick 按本机单调时间取当时三路均已发布的最新槽，未模拟每个订阅者传输。tick 上直接积分会混入状态年龄变化。O1 的姿态、角速度取 A，横向速度取实际输出，位置换点只用 yaw。O2/O3/O4 用 A/C20/C50 快照三维换点，B 同样计算用于公平对照。vy_terms 按 A Header 从归档 twist 复原同 Header 对照，无法消除缓存量测自身的时间差。只有在 ±100 ms 新鲜度窗内唯一匹配的原始值才估计 Kistler 来源时间，可能存在歧义。

补充统计依次运行 `python3 extra.py` 与 `python3 lap4.py`。interim 仅为运行中的第 0 圈试算，不参与最终结果。
