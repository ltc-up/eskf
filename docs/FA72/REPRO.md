# 复现说明

## 环境

基线 `bb620b533b403c193a392574904d6927798fc869`，滤波源码 `10d62eb8ce2354eacddfa56717e18533b9a3f881`。研究分支 `codex/fa68-quality-observer`。本轮只增加离线诊断与文档。生产仓只读，原有未提交修改保留。

依赖 ROS Jazzy、现有消息 overlay、Python NumPy、SciPy、PyYAML、Matplotlib、mcap、ROS Python 消息包、GNU C++ 和 `unshare` 用户网络命名空间。沿用 FA71 的 `build.log`、`kin_verify.log`、已编译 `harness.o`、`imu.o`、`filter.o`、原始 `trace.hpp` 和插桩 `delayed_replay.cpp`，以及 FA69、FA70、FA68、FA57 归档。其来源与构建方式见同级 `FA71_20261228/REPRO.md`。原始输入和有效 YAML 由准备脚本链接到本轮外置目录，各包独立配置。

## 重放

在研究仓执行以下命令，工具只写外置实验目录。完整重放需约十余 GB 磁盘，包含四包原生 ROS 进程。`FA72_DIR` 如需修改，须为现有 experiments 目录下的同级目录，以便复用历史归档。

```bash
cd ~/flyagle/eskf_localizer
export FA72_DIR='/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228'
export OPENBLAS_NUM_THREADS=1
bash docs/FA72/tools/run_all.sh
```

`prepare_publish.py` 生成隔离插桩翻译单元，`build_publish.py` 使用规范构建目录的编译与链接参数。节点对象和回放对象只记录事务与发布状态，不修改滤波数学。`run_publish.sh` 在隔离网络命名空间运行原生节点，随后解码并逐样本比较 Raw、D、Seed、C20。`clone_diag.py` 仅使用已提交事务，并按发布标记校验 Header、P 与 R。`measure.py` 输出跨时刻账本，`velocity_budget.py` 输出最终物理事件账本，`ndt_analysis.py` 输出扫描级诊断。`interpret.py` 对齐 B27 与有限实车参考。`visualize.py` 生成 MCAP、XML 与 PNG。`validate.py` 验证 CRC、ROS 解码和 XML 字段路径。

如仅复核数学及已归档结果，可单独运行工具目录中的 `numeric_check.py`、`native_check.py`、`measure.py`。原始矩阵记录 `*_publish.bin` 为本轮隔离重放产生。外部日志、CSV、MCAP 和源码副本的校验值见 `SHA256SUMS`。工具版本和运行输出保存在外置目录。

## 时间与参考语义

MCAP 中原始通道保留原归档的消息和时间。新增 PointStamped 与 Float64 是离线诊断，Header 或 MCAP 时间为物理时间，不能视为实时接收时间。相对量以地图 XY 分量保存，标量横纵量投影于各窗口固定入口轴。全包多个重叠窗口按可视化脚本的优先级选择入口，`window_start_s` 标记实际入口。重点窗 MCAP 固定单一入口。`finalized` 通道为最终物理历史，不能与发布分账混加。实际窗口及样本覆盖见 `WINDOW_DECOMPOSITION.csv`。

实车 GPS1 为天线参考，跨地图 LiDAR 与原扫描存在共因。缺少独立真值的窗口不生成 GT。PlotJuggler XML 已做字段解析验证，当前环境没有 GUI 加载验证。
