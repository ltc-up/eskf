from qualify import *
from pathlib import Path
import os
sys.path.insert(0,str(Path.cwd().parent/'FA57_20261227'))
from streams import read,write
root=Path.cwd()
for tag in ['zero','blind','drop']:
 d=root/tag;d.mkdir(exist_ok=True);os.chdir(d)
 k='l7';o=O[k]
 a,b=(952.627,971.804) if tag!='drop' else (1030,1032)
 z=dict(np.load(root/'l7_sensors.npz'))
 for i,r in z.items():
  t=(r[:,1]-o)*1e-9;ix=(t>=a)&(t<=b)
  if tag!='drop' and i=='3':r[ix,2:]=0
  if tag=='blind' and i=='2':r[ix,2]=1
  if tag=='drop' and i in ('0','3'):z[i]=r[~ix]
 np.savez('l7_sensors',**z);qualify(k,'hold')
 g=np.load('l7_hold_gate.npz');print(tag,'qualified ticks',sum(g['mode']&(g['t']>=a)&(g['t']<=b)))
 if tag=='zero':
  def stream():
   for r,t,i,b1 in read(root/'l7.in'):
    if i==3 and a<=(t-o)*1e-9<=b:b1=b1[:20]+bytes(32)
    yield r,t,i,b1
  write('l7.in',stream())
  for name in ('l7.yaml','eskf_publish_trace'):
   if not Path(name).exists():Path(name).symlink_to(root/name)
 os.chdir(root)
