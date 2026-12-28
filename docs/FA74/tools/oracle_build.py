"""Build the offline GT-qualification ablation using the native predictor."""
from pathlib import Path
import os,shlex,subprocess as sp
import numpy as np
from score import ts,gt,gy,O
D=Path(os.environ['D'])
B=Path(next(s[6:] for s in (D/'build.log').read_text().splitlines() if s.startswith('build=')))/'eskf_localizer'
vel=np.gradient(gt[:,:2],ts,axis=0)
yaw=np.unwrap(gy)
lat=-np.sin(yaw)*vel[:,0]+np.cos(yaw)*vel[:,1]
rate=np.gradient(yaw,ts)
# Labels only. The predictor never reads GT positions, velocities or attitude.
eligible=(np.linalg.norm(vel,axis=1)<7.)&(abs(rate)<.09)&(abs(lat)<.01)
edges=np.flatnonzero(np.diff(np.r_[False,eligible,False])).reshape(-1,2)
for k in ('sim_closed','fault'):
 with (D/f'{k}_oracle_labels.txt').open('w') as f:
  for a,b in edges:
   start=O[k]+round(float(ts[a])*1e9)
   end=O[k]+round(float(ts[min(b,len(ts)-1)])*1e9)
   f.write(f'{start} {end}\n')
helper=r'''
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <utility>
#include <vector>
namespace oracle74 {
inline bool eligible(int64_t t) {
  static const auto ranges=[] {
    const char* path=std::getenv("FA74_ORACLE_LABELS");
    if(!path) throw std::runtime_error("missing oracle label path");
    std::ifstream f(path);
    if(!f) throw std::runtime_error("cannot open oracle labels");
    std::vector<std::pair<int64_t,int64_t>> r;
    int64_t a,b;
    while(f>>a>>b) r.emplace_back(a,b);
    return r;
  }();
  auto it=std::upper_bound(ranges.begin(),ranges.end(),t,
    [](int64_t v,const auto& r){return v<r.first;});
  return it!=ranges.begin() && t<std::prev(it)->second;
}
}
'''
src=(D/'replay_publish.cpp').read_text()
needle='gate.directionalActive(estimate.x.stamp_ns)'
assert src.count(needle)==1
(D/'replay_oracle.cpp').write_text(helper+src.replace(needle,'oracle74::eligible(estimate.x.stamp_ns)'))
flags=sum([shlex.split(l.split(' = ')[1]) for l in (B/'CMakeFiles/eskf_core.dir/flags.make').read_text().splitlines() if l.startswith('CXX_') and ' = ' in l],[])
sp.run(['g++',*flags,'-I'+str(D),'-O1','-Wno-error','-c',str(D/'replay_oracle.cpp'),'-o',str(D/'replay_oracle.o')],check=True)
cmd=shlex.split((B/'CMakeFiles/eskf_node.dir/link.txt').read_text())
i=cmd.index('CMakeFiles/eskf_node.dir/src/main.cpp.o')
E=D.parent/'FA71_20261228'
cmd[i:i+1]=[str(x) for x in [E/'harness.o',E/'imu.o',E/'filter.o',D/'replay_oracle.o',D/'node_publish.o']]
cmd[cmd.index('-o')+1]=str(D/'eskf_oracle_trace')
sp.run(cmd,cwd=B,check=True)
print('Oracle labels and native predictor built',len(edges),flush=True)
