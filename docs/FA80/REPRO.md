# 复现与证据索引

本机实验根目录为 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA80。保持原始归档只读。复算请使用同级新目录，脚本按所在目录定位数据。原始 Loop44 SQLite 使用 immutable 只读连接。外置盘 T7 未挂载，Loop7 使用已归档真实 CDR 及冻结 NDT。

## 版本

- 起点 393c68a。FA79_native_20261229 下存在 LOOP44_STAGE.md、三臂 Loop44、两组仿真、l7_frozen 和评估文件，完整总报告后续由原任务续跑补齐，未见单独急刹包。另在 SIM-STOP 内按 GT 导数评分强制动。
- f77cc49 为地图策略，5c6585e 为实际 1× ROS 闭环版本，cd5e627 为清理后 Release。最后测试和文档提交不改变运行代码。两个 Release 的 build.log、verify.log 分别位于根目录和 release。verify.txt 对比 4 包 × 4 输出，每组按 h、r、x 检查。闭环未在清理后再次播放，不把冻结一致宣称为并发调度严格等价。
- 工作树只有研究仓一份，生产仓 d88876e5 及其未提交改动未动。Jazzy 加四个固定消息包，单独网络命名空间，生产参数文件只在进程内私有挂载。无控制输出接入。

## 重跑

先确保研究仓已提交并保持干净。在下列命令中新建实验目录，不在旧录包上运行。构建器版本相关缓存和安装前缀仅在外置盘。run_all.sh 校验已安装的研究包，使用 FA69_ASTRA_REVIEW_20261228/causal_observer。各工况可顺序执行。

```bash
set -eo pipefail
cd ~/flyagle/eskf_localizer
B=/media/ltc/新加卷/autoeagle/eskf_build
E=/media/ltc/新加卷/autoeagle/eskf_data/experiments
W=$(mktemp -d "$E/recheck.XXXXXXXX")
cp "$E/FA80/"{run_all.sh,analyze.py,observer.py,tests.py} "$W"
for i in loop44 sim_normal sim_fault; do
  mkdir "$W/$i"
  cp "$E/FA80/$i/"*.{py,yaml,json} "$W/$i/"
done
"$B/eskf-workspace" build >"$W/build.log" 2>&1
"$B/eskf-workspace" verify >"$W/verify.log" 2>&1
git rev-parse HEAD >"$W/launch_ready"
cd "$W"
source /opt/ros/jazzy/setup.bash
source ~/flyagle/auto-eagle/install/local_setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR="$W/log"
for i in sim_normal sim_fault loop44; do
  bash run_all.sh "$i" >"$i.log" 2>&1
  python3 analyze.py "$i"
  python3 observer.py "$i"
done
```

tests.py 复用实际 Release 的编译标志和静态库，首次构建的 build.log 需含 build= 行。若已命中安装缓存，使用对应版本首次构建日志。单测需 gtest、unshare、ip 和回环接口。原始仿真首次启动未删去转发器的 A 客户端，超时归档在 relay_startup。有效日志为 sim_normal.retry.log、sim_fault.retry.log 和 closed.log。

冻结复现实例在 release/frozen。build.py 读取上一级构建目录，用 harness.cpp 替换 main，实际输入排队、触发、状态机和发布仍执行。run 中的解析器相对目录要求保持层级。Loop44 输入由 frozen/merge.py 合并 FA75_delivery/l44.in 和数据库 85、22、16、26、18 号话题。回放中把 ID 11 的原始车轮四字段桥为 EAV26，不使用 ID 4 的 converter。故障注入脚本 inject.py 生成三个 Radar 丢帧流和 60 ms 光学延迟流。对照命令为 bash run l44 N、LIMIT=1180 bash run l7 L、bash run sim_closed Sim、bash run fault Fault，注入则为 bash fault_run short short 等。Loop7 限定 1180 s，因为之后冻结 IMU 已结束，最初 1300 s 试跑的 L7 文件仅作失败记录。早期外置变体 variant.py、strong.py、ramp.py 基于起点源码和旧构建，后续 fallback.py、extra.py、guard.py、aligned.py 基于清理后源码，不进入运行配置。

## 分析与可视化

metrics.py 读取 FA79、冻结与新闭环结果，budgets.py 接受工况名，presentation.py 每次接受一个工况名，validate.py 验证 XML 引用。重评分请保留对应外置目录结构，包括 frozen/sensors.npz、release/frozen 和同级历史归档。comparison.mcap 配 comparison.xml。物理时间在 /compare 下，PointStamped 三通道复用 x/y/z，非空间量只作曲线。全局 XY 单位 m，局部图各轨迹从自身入窗起点扣除后投到相同轴，单位 mm，不能读作绝对误差。GT_error_mm 为纵、横向。输入 r/k/w 为后轴 Radar 拟合、换点 Kistler、原始后轮均值，z 为可用标记，轮速曲线未补转向。sources 为 vx、vy、IMU，编码 0 未报告或无效、1 Wheel、2 Kistler、3 Radar、4 Bosch、5 VectorNav。无 Radar 的仿真按 vy_valid 推定 Kistler。健康快照约 10 Hz，不是逐事件接受日志。

map_dim_info_nis 为维数、受限方向信息比例和 NIS。gain_innovation 为增益前两行范数和原始平面创新范数。joseph_xy_mm 是历史 IMU 原点修订，frontier_xy_mm 含传播，raw_delta_minus_integral_mm 为 Raw 相邻差扣除梯形速度积分，D_minus_Raw_mm 为同 Header 跟踪差。attitude 为 yaw/pitch/roll，pose_variances 为 Raw XYZ 对角项，frozen_bax_bay_bgz 只来自冻结节点，非闭环偏置。gaps_ms 为 Header 与记录接收间隔，consumed 为 D 是否在 checked 和 Observer 中出现。实车没有 GT 层。Observer 为实际质心位置反算后轴。已检查 CRC 和 XML 引用，未在桌面交互加载。PNG 按等比例绘制，PlotJuggler 的锁轴行为取决于本地版本。

## 续跑补充
FA80 原窗口额度耗尽前已完成三包闭环、源码清理、冻结对照、可视化和50项校验清单。续跑将它们核验，不覆盖原目录。Loop44最长Observer时效断流触发单独一次清理后Release复跑；参见同级 FA80_recheck_20261229/run_recheck.sh、verify.log、loop44.log、loop44.obs、各数据包。
