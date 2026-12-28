# 复现说明

## 环境与边界

研究仓 `~/flyagle/eskf_localizer`，原始基线 `10d62eb8ce2354eacddfa56717e18533b9a3f881`。生产仓只读。外置归档位于 `/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA71_20261228`，构建入口为外置 `eskf_build/eskf-workspace`。本次依赖 FA57、FA68、FA69、FA70 归档及原始输入、ROS Jazzy、生产仓已有的已编译转换器和依赖。运行使用独立网络命名空间，未连接车辆控制。

```bash
cd ~/flyagle/eskf_localizer
git status --short --branch
git rev-parse HEAD
B='/media/ltc/新加卷/autoeagle/eskf_build'
"$B/eskf-workspace" build
"$B/eskf-workspace" verify
```

归档中的 build.log、verify.log 记录实际基线构建和库前缀。切换提交后须重新生成构建日志并核对 overlay。以下命令在外置 FA71 目录运行。重放和生成会覆盖本目录同名结果，应先备份归档或在独立外置实验目录中准备相同依赖。

```bash
cd '/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA71_20261228'
python3 generate.py
source /opt/ros/jazzy/setup.bash
for f in ../../../eskf_build/install/messages/*/share/*/package.bash; do source "$f"; done
source "$(sed -n 's/^install=//p' verify.log | head -1)/local_setup.bash"
source ~/flyagle/auto-eagle/install/local_setup.bash
python3 compile.py
for k in sim_closed fault l44 l7; do
  ./run_one.sh "$k" eskf
  ./run_one.sh "$k" prod
done
./parse.sh
python3 equality.py
OPENBLAS_NUM_THREADS=1 python3 analyze_full.py
OPENBLAS_NUM_THREADS=1 python3 details.py
python3 summarize.py
python3 ndt_detail.py
python3 component_budget.py
OPENBLAS_NUM_THREADS=1 python3 verify_production.py
./numeric_check.sh
./regression.sh
```

诊断反事实仅用于归因，存在故意不一致的均值与协方差，不可部署。运行方式如下。

```bash
for k in sim_closed fault l44 l7; do
  for m in mean cov; do
    ./run_cf.sh "$k" "$m"
    FA71_CF_ENTRY_TRACE=1 ./run_cf.sh "$k" "$m"
  done
done
python3 entry_check.py
OPENBLAS_NUM_THREADS=1 python3 cf_score.py
OPENBLAS_NUM_THREADS=1 python3 visualize.py
OPENBLAS_NUM_THREADS=1 python3 plots.py
OPENBLAS_NUM_THREADS=1 python3 budget_plots.py
python3 validate.py
# decode_ros.py 需先加载 ROS 与相同消息 overlay
python3 decode_ros.py
sha256sum -c SHA256SUMS
```

完整矩阵记录为自描述二进制，`analyze_full.py:records` 为读取入口。事务提交标记和事件身份用于重建最终物理历史。实际回调、最终事件和正式输出分别记录，不可跨账本相加。原始 trace 仅覆盖 run_one.sh 中列出的窗口，整包 Raw/D/Seed 与 B27 一致性比较见 EQUALITY.csv。生产每次更新的 P_current,history 在原始二进制中。MCAP 继承 FA70 的物理时间及坐标定义，新增分析通道按 100 ms 分桶，状态取最后值，修正取桶内和。分析通道时间为派生物理时间，不是实际回调墙钟。实际回调计时不能从 MCAP 播放时间推断。

`ROS_DECODE_CHECK.json` 记录每个通道首条消息的 ROS 反序列化，`VISUAL_VALIDATION.json` 记录 CRC、排序和布局引用。未在本机验证 PlotJuggler GUI 实际加载。历史 B15/B27、Raw/D 与 Observer 记录继承 FA70 的验证口径，不能据此宣称新的 1× 实车负载或闭环验证。

生产数值复核使用 `OPENBLAS_NUM_THREADS=1 python3 verify_production.py`，输出 PROD_NUMERICAL_CHECKS.json。历史评分 CSV 继承 FA70 基线，逐事件新账本见 INDEX.md。静止模式分析通道的零值来自生效配置禁用该模式。来源计数为 100 ms 内最终接受事件数。矩阵记录中的时间为物理事件时间，实际回调到达使用回放输入记录和输出 ledger。未记录每个内部矩阵操作的独立墙钟耗时。
