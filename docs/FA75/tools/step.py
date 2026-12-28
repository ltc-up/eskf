from score import *
import mmap
sys.path.insert(0,str(D.parent/'FA71_20261228'))
from analyze_full import records
out=[]
for k in ['fault','sim_closed']:
 o=O[k]
 for stamp in [228.054831,378.944884]:
  u,n=axis(np.interp(stamp,ts,gy));l=np.array([1.465,-.172,.353])
  with open(k+'_C_publish.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
   for a,b,t,e,tx,et,kind,_ in records(buf,decode=False):
    time=(t-o)*1e-9
    if abs(time-stamp)>.15 or kind not in ['ESKF_UPD:NHC','ESKF_UPD:KISTLER','ESKF_UPD:LIDAR','PUBLISH_RAW']:continue
    m=next(records(buf,a,b))[-1]
    r=dict(case=k,focus=stamp,t=time,event=e,tx=tx,kind=kind)
    if kind=='PUBLISH_RAW':
     r['y_mm']=((m['x'][0]-m['R']@l)[:2]-interp(np.array([time]),ts,gt[:,:2],.15)[0])@n*1000
    else:
     d=((m['x1'][0]-m['R1']@l)-(m['x0'][0]-m['R0']@l))[:2]
     r.update(dy_mm=d@n*1000,accepted=m['status'][0,0],nis=m['status'][0,1],r0=m['r'].flat[0],R00=m['R'][0,0])
    out.append(r)
save('STEP_TRACE',out)
