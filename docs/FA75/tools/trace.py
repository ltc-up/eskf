from probe import *
import os,runpy
R=Path.home()/'flyagle/eskf_localizer'
os.environ['FA72_DIR']=str(D)
runpy.run_path(str(R/'docs/FA72/tools/prepare_publish.py'))
g=(E/'generate.py').read_text()
exec(g[g.index("s=(R/'src/kalman_filter/imu_propagation.cpp'"):g.index("s=(P/")])
exec(g[g.index("s=(R/'src/estimation/delayed_replay.cpp'"):g.index("s=(D/'ekf_module.cpp'")])
p=D/'delayed_replay.cpp'
p.write_text(p.read_text().replace('      fa71::event_id=fa71::transaction_id=0;', '      if(fa71::committed) fa71::last_commit_id.store(fa71::transaction_id);\n      fa71::event_id=fa71::transaction_id=0;'))
b=build('v2.log')
compile(b,D.parent/'FA69_20261228/harness.cpp',D/'restore_harness.o','eskf_node')
from concurrent.futures import ThreadPoolExecutor
def job(name):
 compile(b,D/(name+'.cpp'),D/(name+'.o'),'eskf_node' if name=='node_publish' else 'eskf_core')
names=['delayed_replay','imu_propagation','eskf_filter','node_publish']
with ThreadPoolExecutor(3) as pool:list(pool.map(job,names))
link(b,'eskf_publish_trace',[D/'restore_harness.o']+[D/(x+'.o') for x in names])
for name in ['events','slow']:
 compile(b,name+'.cpp',name+'.o')
 link(b,'final' if name=='events' else 'slow',[D/(name+'.o')])
link(b,'restore',[D/'restore_harness.o'])
