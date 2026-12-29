# FA78 复现
本机依赖：Python3 NumPy/SciPy/Matplotlib/MCAP、Eigen、g++、FA75_delivery 原生库及冻结输入（保持原版），FA76_vehicle_20261228/replay.py，FA52 GT 和 FA68 B27历史。研究源 eafabf8，核心 src/include 与 FA75 761c5f0 相同。不要修改生产仓或已有归档。
在 experiments 下建立新 FA78 目录，复制本仓 docs/FA78/tools 代码（修正版 prepare.py）到该目录。运行：
```bash
cd "$NEW_FA78_EXPERIMENT_DIR"
R=$HOME/flyagle/eskf_localizer
X=/media/ltc/新加卷/autoeagle/eskf_data/experiments
P=$(grep '^build=' "$X/FA75_delivery/v2.log"|cut -c7-)/eskf_localizer
python3 patch_core.py
g++ -std=c++17 -O1 -g0 -I"$R/include" -I/usr/include/eigen3 -c delayed_replay_fa78.cpp -o delayed_replay_fa78.o
g++ -std=c++17 -O2 -g0 -I"$R/include" -I/usr/include/eigen3 core.cpp delayed_replay_fa78.o "$P/libeskf_core.a" -o core15
python3 prepare.py
bash run.sh
g++ -std=c++17 -O2 -I"$R/include" -I/usr/include/eigen3 tracker_check.cpp -o tracker_check
OPENBLAS_NUM_THREADS=1 python3 verify.py >verification.log 2>&1
```
prepare.py 写入相同选择/固定种子/初值/资格的4种输入及2套时序。run.sh 运行所有臂、消融及评分。所有 Header 精确 int64；不要将 CSV 的 Header 读成浮点数。score.py 仅使用 GT 做评价。native 组用于核对共同输入代理。Dcommon 是复用原生 RearTracker 数学的共同输出，不等于新的原生ROS D。
当前归档顶层 prepare.py 是无效 v1；v2/prepare.py 才是修正版，最终数据在 v2/。仓库 tools/prepare.py 为 v2 版本。 
