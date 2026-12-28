# FA76 复现说明

来源：FA75_delivery/INPUTS.sha256 的 SIM 冻结输入；FA71_20261228 的实车入口、trace0、trace1、ESKF_STATES.csv 和 *_eskf.bin。当前外部目录只保存研究产物；不修改旧实验。使用同一个 Python/NumPy/SciPy 及 MCAP/matplotlib 环境。新复现目录需拷贝下列脚本并保持 ROOT/REF 路径一致，不覆盖原结果。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B - <<'PY'
from replay import load_raw, run
for case in ['sim_closed','fault']:
    events,counts=load_raw(case)
    for mode in ['vel','hybrid','colored','sep_vel','sep_hybrid','axial','nomap','contact','axial_contact','causal_axial','causal_taper']:
        run(case,mode,events,counts)
PY
python3 -B synthetic.py
MPLCONFIGDIR="$PWD/mplcache" python3 -B score.py
python3 -B entry_cov.py
python3 -B real_windows.py
```

所有图表和数据都由这些脚本生成。验证 `sha256sum -c SHA256SUMS`。PlotJuggler 加载相应 MCAP，然后加载 FA76.xml；优先对比 GT、FA75_D、B27、causal_taper。固定窗 axial/axial_contact 为离线干预，不用于部署。模型未接入 ROS 实时链、未进行 Seed–NDT 闭环；实车仅短窗 Header 回放诊断，不作实车精度承诺。
