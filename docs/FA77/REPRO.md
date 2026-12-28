# 复现

依赖 FA76_vehicle_20261228/replay.py、real_windows.py、l44_66_entry_cov.npz，FA71_20261228/l44_trace0.npz、trace1、FA75_delivery/l44.in/yaml，FA26_R.wxp5J2ew/paired_frames.csv 和原始 Loop44 SQLite DB（只读）。GPS1/独立LiDAR评分沿用历史数据，不参与估计。

拷贝脚本到新实验目录，不覆盖原归档。
```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B replay_radar.py
python3 -B - <<'PY'
from replay_radar import *
rw.W={'l44':[(4.,END)]};events,counts,legacy=rw.load('l44');assert legacy
events+=radar_records()
rank={2:0,11:1,0:2,1:3,3:4,4:4,12:5,7:6};events.sort(key=lambda z:(z[0],rank[z[1]],z[2]))
ref=np.load(rw.E/'l44_trace0.npz');entry=np.load(FA76/'l44_66_entry_cov.npz')
for start,bg,ba,P,tag in [(66.,entry['bg'],entry['ba'],entry['P'],'66'),(4.,np.zeros(3),np.zeros(3),None,'start')]:
 for arm in ['radar_hold','radar_hold250','radar_holdmean']:
  run(tag+'_'+arm,start,'causal_taper',True,events,ref,bg,ba,P)
PY
python3 -B synthetic_hold.py
MPLCONFIGDIR="$PWD/mplcache" python3 -B score.py
sha256sum -c SHA256SUMS
```
复现过程中原 Header 不修改；本轮为离线排序，不能替代实际 DelayedReplay 到达时序与闭环。加载 FA77_start.mcap 或 FA77_66.mcap 与 FA77.xml。主对照 /fa77/radar_hold250/xy、/fa77/radar_holdmean/xy、/fa77/Production/xy。速度 /fa77/radar_holdmean/velocity 与 /fa77/radar_measurement/velocity 可用于核对源交接，Radar raw曲线含所有已合格扫描（不等于融合接受）。
