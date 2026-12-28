"""Build offline common-qualification ablations using the native C++ core."""
from pathlib import Path
import os,subprocess as sp,shlex
D=Path(os.environ['D']);R=Path.home()/'flyagle/eskf_localizer'
B=Path(next(x[6:] for x in (D/'build.log').read_text().splitlines() if x.startswith('build=')))/'eskf_localizer'
old=sp.check_output(['git','show','e87fbdb:src/estimation/delayed_replay.cpp'],cwd=R,text=True)
scale='''
#ifdef ESKF_FA74_ABLATION
  if (o.source == "LIDAR" && parked::age(e.stamp_ns) >= 0. &&
      std::getenv("FA74_LIMIT_MAP"))
    o.R *= std::pow(1. + parked::age(e.stamp_ns), 2);
#endif
'''
old='#include "eskf_localizer/kalman_filter/parked_schedule.hpp"\n'+old
old=old.replace('  const Estimate update_before = s.estimate;',scale+'  const Estimate update_before = s.estimate;')
# A uses the original inertial/NHC path, B the FA73 contact path.
cur=(R/'src/estimation/delayed_replay.cpp').read_text()
cur='#include "eskf_localizer/kalman_filter/parked_schedule.hpp"\n'+cur
cur=cur.replace('gate.directionalActive(estimate.x.stamp_ns)','parked::age(estimate.x.stamp_ns) >= 0.')
cur=cur.replace('  const Estimate update_before = s.estimate;',scale+'  const Estimate update_before = s.estimate;')
for model,src,macro in [('A',old,''),('B',old,'-DESKF_FA73_RESEARCH'),('C',cur,'-DESKF_FA74_RESEARCH')]:
 p=D/f'ablate_{model}.cpp';p.write_text(src)
 flags=sum([shlex.split(l.split(' = ')[1]) for l in (B/'CMakeFiles/eskf_core.dir/flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
 sp.run(['g++',*flags,'-O2','-DESKF_FA74_ABLATION',*([macro] if macro else []),'-c',str(p),'-o',str(D/f'ablate_{model}.o')],check=True)
 cmd=shlex.split((B/'CMakeFiles/eskf_node.dir/link.txt').read_text())
 E=D.parent/'FA71_20261228';i=cmd.index('CMakeFiles/eskf_node.dir/src/main.cpp.o')
 cmd[i:i+1]=[str(x) for x in [E/'harness.o',E/'imu.o',E/'filter.o',D/f'ablate_{model}.o',D/'node_publish.o']]
 cmd[cmd.index('-o')+1]=str(D/f'eskf_ablate_{model}')
 sp.run(cmd,cwd=B,check=True)
 print('linked',model,flush=True)
