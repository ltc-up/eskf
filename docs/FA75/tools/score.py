"""Score native publications against SIM GT on physical header time."""
from pathlib import Path
import csv,os,sys,collections
import numpy as np
sys.path.insert(0,str(Path.cwd().parent/'FA70_20261228'))
from analyze import tracks,ts,gt,gy,interp,O,W,axis,rms,Rotation
D=Path.cwd()
def save(name,rows):
 if not rows:return
 with open(name+'.csv','w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def load(k,tag,i):
 z=np.load(k+'_'+tag+'_pub'+str(i)+'.npz');x=z['x']
 return z['h'],x[:,:2],np.unwrap(Rotation.from_quat(x[:,3:7]).as_euler('ZYX')[:,0]),x[:,7:9]
def runs(t,m,minlen):
 edges=np.flatnonzero(np.diff(np.r_[False,m,False])).reshape(-1,2)
 return [(float(t[a]),float(t[b-1])) for a,b in edges if t[b-1]-t[a]>=minlen]
def windows(k):
 v=np.gradient(gt[:,:2],ts,axis=0);ang=np.unwrap(gy)
 lon=v[:,0]*np.cos(ang)+v[:,1]*np.sin(ang)
 speed=np.linalg.norm(v,axis=1);acc=np.gradient(lon,ts)
 turn=abs(np.gradient(ang,ts))
 out=[('focus',a,b) for a,b in [(76.54,97.54),(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(335.745,342),(378.47,411.44)]]
 for name,m,dur in [('stop',speed<.001,.5),('creep',(abs(lon)>=.001)&(speed<.05),.5),('reverse',lon<-.01,.3),('turn',(speed<8)&(turn>.05),.3),('brake',acc<-1,.3),('start',acc>1,.3)]:
  out += [(name,a,b) for a,b in runs(ts,m,dur)]
 return out
def main():
 full=[];park=[];cross=[];start=[];sensor=[]
 for k in ['sim_closed','fault']:
  o=O[k];tr=tracks(k);tr.pop('B15')
  for tag,labels,base in [('hold',['FA73Raw','FA73D'],D.parent/'FA73'),('DIR',['FA74BRaw','FA74BD'],D.parent/'FA74B_20261228'),('C',['FA75Raw','FA75D'],D)]:
   old=D;os.chdir(base)
   for i,n in enumerate(labels):tr[n]=load(k,tag,i)
   os.chdir(old)
  h=tr['FA75D'][0];t=(h-o)*1e-9
  g=interp(t,ts,gt[:,:2],.15);a=interp(t,ts,np.unwrap(gy),.15)
  u=np.column_stack([np.cos(a),np.sin(a)]);n=np.column_stack([-np.sin(a),np.cos(a)])
  vgt=np.gradient(gt[:,:2],ts,axis=0);vg=interp(t,ts,vgt,.15)
  speed=np.linalg.norm(vg,axis=1)
  win=windows(k)
  for label,(hh,p,y,v) in tr.items():
   q=interp(t,(hh-o)*1e-9,p);vv=interp(t,(hh-o)*1e-9,v)
   ok=np.isfinite(q).all(1)&np.isfinite(g).all(1)
   err=q-g;el=(err*n).sum(1);eo=(err*u).sum(1)
   for group,mask in [('all',np.ones(len(t),bool)),('high',speed>=25),('low',speed<=8)]:
    ix=ok&mask;adj=ix[1:]&ix[:-1]&(np.diff(t)<.05)
    if not ix.any():continue
    full.append(dict(case=k,output=label,group=group,n=ix.sum(),expected=mask.sum(),coverage=ix.sum()/mask.sum(),xy_rms_mm=rms(err[ix])*1000,lon_rms_mm=rms(eo[ix])*1000,lat_rms_mm=rms(el[ix])*1000,max_xy_mm=np.linalg.norm(err[ix],axis=1).max()*1000,lat_step_max_mm=abs(np.diff(el)[adj]).max()*1000))
   for kind,aa,bb in win:
    ix=np.flatnonzero(ok&(t>=aa)&(t<=bb))
    if len(ix)<3:continue
    U,N=axis(np.interp(aa,ts,gy));qq=q[ix];gg=g[ix];rel=qq-qq[0];gr=gg-gg[0];er=rel-gr
    e=err[ix];lat=e@N;lon=e@U;dv=vv[ix];tt=t[ix]
    row=dict(case=k,kind=kind,start=aa,end=bb,output=label,n=len(ix),xy_rms_mm=rms(e)*1000,lat_error_ptp_mm=np.ptp(lat)*1000,lon_error_ptp_mm=np.ptp(lon)*1000,lat_step_max_mm=abs(np.diff(lat)).max()*1000,net_lon_mm=rel[-1]@U*1000,gt_lon_mm=gr[-1]@U*1000,net_lat_mm=rel[-1]@N*1000,gt_lat_mm=gr[-1]@N*1000,relative_lon_rms_mm=rms(er@U)*1000,relative_lat_rms_mm=rms(er@N)*1000,path_mm=np.linalg.norm(np.diff(qq,axis=0),axis=1).sum()*1000,vx_rms_mps=rms(dv[:,0]),vy_rms_mps=rms(dv[:,1]),entry_xy_mm=np.linalg.norm(e[0])*1000,end_xy_mm=np.linalg.norm(e[-1])*1000)
    park.append(row)
    if kind in ('start','brake') or aa in (192.72,198.445):start.append(row)
    if kind=='focus' and aa in (78,198.445,192.72):
     for sec in [.1,.5,1,2,5]:
      j=np.searchsorted(tt,tt[0]+sec)
      if j<len(tt):start.append(dict(case=k,kind='recovery',start=aa,end=tt[j],output=label,horizon_s=sec,xy_mm=np.linalg.norm(e[j])*1000,net_lon_mm=rel[j]@U*1000))
  path=D/f'{k}_C_clone.csv'
  groups=collections.defaultdict(list)
  for r in csv.DictReader(open(path)):groups[float(r['start']),float(r['end'])].append(r)
  for (aa,bb),rs in groups.items():
   v=lambda name:np.array([float(r[name]) for r in rs])
   tt=(np.array([int(r['t_ns']) for r in rs])-o)*1e-9
   n=np.array([v('normal_x')[0],v('normal_y')[0]]);u=np.array([n[1],-n[0]])
   g=interp(tt,ts,gt[:,:2],.15);g=(g-g[0])
   d=interp(tt,(h-o)*1e-9,tr['FA75D'][1])
   for name,axisvec in [('lat',n),('lon',u)]:
    m=v('M_'+name);c=v('C_'+name);sig=v('sigma_relative' if name=='lat' else 'sigma_lon')
    er=m-g@axisvec;dp=(d[-1]-d[0])@axisvec
    cross.append(dict(case=k,start=aa,end=bb,axis=name,M_mm=m[-1]*1000,C_mm=c[-1]*1000,gt_mm=g[-1]@axisvec*1000,relative_error_rms_mm=rms(er)*1000,sigma_end_mm=sig[-1]*1000,sigma_mean_mm=sig.mean()*1000,outside_2sigma=np.mean(abs(er)>2*sig+1e-10),D_feedback_mm=(dp-m[-1]-c[-1])*1000,absolute_end_mm=v('sigma_absolute')[-1]*1000))
  # Raw speed signals, before any arbitration, for the micro-motion interval.
  s=np.load(D.parent/'FA73'/f'{k}_sensors.npz')
  for key,names in [('1',['kistler_x','kistler_y']),('2',['status']),('3',['wheel_fl','wheel_fr','wheel_rl','wheel_rr'])]:
   z=s[key];tt=(z[:,1].astype('i8')-o)*1e-9;ix=(tt>=78)&(tt<=97)
   for j,name in enumerate(names):
    vals=z[ix,2+j];sensor.append(dict(case=k,signal=name,n=len(vals),mean=np.mean(vals),median=np.median(vals),std=np.std(vals),min=np.min(vals),max=np.max(vals),unique=len(np.unique(vals))))
 save('PARKING_COMPARISON',park);save('START_STOP_COMPARISON',start);save('HIGH_SPEED_COMPARISON',full);save('CROSS_TIME_COMPARISON',cross);save('SENSOR_MICRO_MOTION',sensor)
if __name__=='__main__':main()
