import os,runpy
from pathlib import Path
D=Path(os.environ['D'])
T=Path(__file__).resolve().parents[2]/'FA72/tools'
runpy.run_path(str(T/'prepare_publish.py'))
R=Path.home()/'flyagle/eskf_localizer'
E=D.parent/'FA71_20261228'
g=(E/'generate.py').read_text()
exec(g[g.index("s=(R/'src/estimation/delayed_replay.cpp'"):g.index("s=(D/'ekf_module.cpp'")])
s=(D/'delayed_replay.cpp').read_text().replace('      fa71::event_id=fa71::transaction_id=0;', '      if(fa71::committed) fa71::last_commit_id.store(fa71::transaction_id);\n      fa71::event_id=fa71::transaction_id=0;')
imu=(E/'imu_propagation.cpp').read_text()
probe=imu[imu.index('  if (fa71::enabled'):imu.index('  e = next;')]
probe=probe.replace('next.x','next.x').replace('pack(e)','pack(before)').replace('e.x.R','before.x.R').replace('e.P','before.P')
probe=probe.replace('  if (fa71::enabled(next.x.stamp_ns)) {','').rstrip()[:-1].replace('{"Q",m.Q}','{"Q",m.Q},{"extra",q}')
s=s.replace('      if (!directional::predict','      const Estimate before=estimate;\n      if (!directional::predict',1)
needle='      continue;\n    }\n#endif\n    const bool active'
s=s.replace(needle,'      const Estimate next=estimate;\n      if(fa71::enabled(next.x.stamp_ns)){\n'+probe+'\n      }\n'+needle,1)
(D/'replay_publish.cpp').write_text('#define ESKF_FA74_RESEARCH\n'+s)
exec((T/'build_publish.py').read_text().replace("E/'build.log'","D/'build.log'"))
