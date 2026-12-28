# 重放与校验

当前单工作树 codex/fa68-quality-observer，起点 608b791。清理 8ffa236，最终算法 761c5f0，测试截止 6ee71c5。implementation.patch 包含三个阶段，可在 608b791 检查正向应用。未改生产配置。原始结果位于 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA75_delivery，v2.log 和 closed_v3 是脚本保留的文件名，实际提交见 v2.log。父目录的 FA75、FA75_final 是中间实验，不能替代本目录的最终版本。

## 本机复现

保留 Jazzy、生产只读 overlay、原生消息、FA57/69/70/71/72/73/74/74B 实验目录、原始包、地图及标定。脚本复用本机归档中的冻结输入、GT、历史输出、FA69 Observer 和 NDT 运行程序，不能只复制 Git 到空机器重放。先核对工作区、外盘空间与当前提交。全流程使用全新的实验子目录，禁止覆盖归档。

```bash
set -eo pipefail
R=$HOME/flyagle/eskf_localizer
X=/media/ltc/新加卷/autoeagle
T=$R/docs/FA75/tools
cd "$R"
git status -sb
git worktree list
Q=$X/eskf_data/experiments/FA75_$(date +%Y%m%d_%H%M%S)
mkdir "$Q"
"$X/eskf_build/eskf-workspace" build >"$Q/v2.log" 2>&1
"$X/eskf_build/eskf-workspace" verify >"$Q/verify.log" 2>&1
cd "$Q"
bash "$T/init.sh"
bash tests.sh
bash run.sh
bash verify_native.sh
source env.sh v2.log
python3 ablate.py
for arm in Map Bin Prior; do
 for k in sim_closed fault; do
  bash ablate.sh "$k" "$arm" >"$k.$arm.log" 2>&1
 done
done
python3 ablate_score.py
python3 "$T/step.py"
bash report_eval.sh
```

run.sh 先完成冻结输入，再并行进行冻结分账与两组独立闭环。闭环使用独立网络命名空间、只开启 loopback，保留原 ROS 时间和接收时间。核查 closed_v3_*/ros_full/eskf_A.yaml、节点实参、verify.log、各进程日志及退出状态。启用候选需设置 nhc.enabled=false、nhc.independent_gate=false、nhc.directional_contact=true。D 时间常数 0.2 s。关闭用归档 REF 的原配置。禁止把 SIM 零码参数直接用于实车。

原反例来自 FA75/old_events.csv。要独立重建旧增益，使用 608b791 头文件匹配 FA74B 的原库，不能混用新版快照 ABI。在上述新目录执行

```bash
mkdir old_abi
git -C "$R" archive 608b791 include | tar -x --strip-components=1 -C old_abi
python3 components.py
./components > parts.txt 2> parts_events.csv
```

parts.txt 只取八列数字行，对照 GAIN_COMPONENTS.csv。当前库的 final、slow、smooth 分别由 build_trace.sh、verify_native.sh 构建。CANONICAL_CHECK 以未插桩二进制复核探针输出。完整重放的线程调度、配准和接收时刻可能变化，逐帧相同仅用于确定性冻结对照。归档内运行 sha256sum -c SHA256SUMS，仓内在根目录运行 sha256sum -c docs/FA75/SHA256SUMS。INPUTS.sha256 单独校验外部链接输入。
