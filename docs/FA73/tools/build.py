import os,runpy
from pathlib import Path
D=Path(os.environ['FA72_DIR'])
T=Path(__file__).resolve().parents[2]/'FA72/tools'
runpy.run_path(str(T/'prepare_publish.py'))
R=Path.home()/'flyagle/eskf_localizer'
E=D.parent/'FA71_20261228'
g=(E/'generate.py').read_text()
exec(g[g.index("s=(R/'src/estimation/delayed_replay.cpp'"):g.index("s=(D/'ekf_module.cpp'")])
s=(D/'delayed_replay.cpp').read_text().replace('      fa71::event_id=fa71::transaction_id=0;', '      if(fa71::committed) fa71::last_commit_id.store(fa71::transaction_id);\n      fa71::event_id=fa71::transaction_id=0;')
imu=(E/'imu_propagation.cpp').read_text()
probe=imu[imu.index('  if (fa71::enabled'):imu.index('  e = next;')]
s=s.replace('      if (!parked::predict','      const Estimate e = next;\n      if (!parked::predict').replace('      estimate = next;',probe+'      estimate = next;')
(D/'replay_publish.cpp').write_text('#define ESKF_FA73_RESEARCH\n'+s)
b=(T/'build_publish.py').read_text()
exec(b)
