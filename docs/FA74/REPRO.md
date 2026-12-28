# 复现

> 历史复现说明：本文件描述 5300726 时的编译宏实现。FA74B 将其改为实例级配置，原宏不再切换模型；不要在当前工作树直接按旧宏假设运行历史脚本。原实验产物和源码提交仍可审计。FA74B 复现使用其独立文档和运行参数。

研究 checkout 为 ~/flyagle/eskf_localizer。数据和产物在 /media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74。脚本依赖既有 FA57、FA69、FA71、FA72、FA73 外置实验材料。不要在生产仓构建。ROS Jazzy 和项目消息 overlay 需可用。

## 研究构建

使用外置 eskf_build 的 eskf-workspace 入口生成常规 Release overlay。CMake 选项 ESKF_FA74_RESEARCH 默认关闭。研究构建可在外置目录用 -DESKF_FA74_RESEARCH=ON、-DBUILD_TESTING=ON 配置。运行 ctest --output-on-failure。原测试中两项假定旧 NHC 开启，研究开关下会失败。专项测试脚本也直接链接研究 replay 对象运行。

## 冻结回放和评分

以下步骤使用全新外置目录，避免覆盖归档。需保留同一 experiments 目录中的 FA57、FA69、FA70、FA71、FA72、FA73 参考材料，以及原构建日志指向的 overlay。闭环还需要用户命名空间和网络隔离可用。

~~~bash
R=$HOME/flyagle/eskf_localizer
export FA74_DIR=/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74_REPRO
bash "$R/docs/FA74/tools/init_repro.sh"
source "$R/docs/FA74/tools/env.sh"
python3 "$R/docs/FA74/tools/build.py"
for k in sim_closed fault; do
  bash "$R/docs/FA74/tools/run.sh" "$k" C
  python3 "$R/docs/FA74/tools/clone.py" "$k"
  python3 "$R/docs/FA74/tools/extract.py" "$k"
done
python3 "$R/docs/FA74/tools/score.py"
python3 "$R/docs/FA74/tools/covariance.py"
python3 "$R/docs/FA74/tools/recovery.py"
python3 "$R/docs/FA74/tools/events.py"
bash "$R/docs/FA74/tools/test.sh"
~~~

## 消融与闭环

消融编译使用原始 A/B 源码和当前 C 源码。FA73 资格时间表只用于此离线消融。正式候选闭环不读取该时间表。

~~~bash
python3 "$R/docs/FA74/tools/ablation_build.py"
for arm in A0 A1 B0 B1 C0 C1; do
  for k in sim_closed fault; do
    bash "$R/docs/FA74/tools/ablate_run.sh" "$k" "$arm"
  done
done
python3 "$R/docs/FA74/tools/ablation_score.py"
python3 "$R/docs/FA74/tools/oracle_build.py"
for k in sim_closed fault; do
  bash "$R/docs/FA74/tools/oracle_run.sh" "$k"
done
python3 "$R/docs/FA74/tools/oracle_score.py"
bash "$R/docs/FA74/tools/closed.sh"
python3 "$R/docs/FA74/tools/closed_score.py"
bash "$R/docs/FA74/tools/consume.sh"
~~~

闭环脚本在隔离网络与私有挂载命名空间运行，使用只读生产配置的私有覆盖和外置日志目录。原始 rosbag 的时间轴保持不变。实际完成的 Observer 消费命令、日志和录包位于外置目录 review_normal_75_26 与 review_fault_192_10。需要使用已编译的 FA69 隔离 Observer 及当前 overlay 的配对门。

## 可视化

~~~bash
for k in sim_closed fault; do
  python3 "$R/docs/FA74/tools/visualize.py" "$k"
done
python3 "$R/docs/FA74/tools/plots.py"
python3 "$R/docs/FA74/tools/validate.py"
~~~

MCAP 中保留原始参考流并添加 FA74 派生流。派生误差使用 GT 插值作评价，缺口不补帧。原闭环录包保留真实接收时间，冻结对照 MCAP 以 Header 时间组织。GUI 未实际启动。完整 CRC、逐消息解码和 XML 路径检查已执行。
