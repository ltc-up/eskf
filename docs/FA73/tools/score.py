from pathlib import Path
import csv,sys,collections,numpy as np
sys.path.insert(0,'../FA70_20261228')
from analyze import tracks,ts,gt,gy,interp,O,W,axis,rms,Rotation
def save(name,rows):
 with open(name+'.csv','w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
  w.writeheader();w.writerows(rows)
def load(k,tag,i):
 z=np.load(k+'_'+tag+'_pub'+str(i)+'.npz');x=z['x']
 return z['h'],x[:,:2],np.unwrap(Rotation.from_quat(x[:,3:7]).as_euler('ZYX')[:,0]),x[:,7:9]
def alltracks(k):
 tr=tracks(k);tr.pop('B15')
 for tag in ['S','native','strict','real','hold','wrong']:
  if not Path(k+'_'+tag+'_pub1.npz').exists():continue
  for i in [0,1]:tr[tag+['Raw','D'][i]]=load(k,tag,i)
 return tr
def score():
 full=[];park=[];start=[];checks=[]
 for k,o in O.items():
  sim=k in ('fault','sim_closed')
  tr=alltracks(k)
  h,_,yaw,v=tr['D'];t=(h-o)*1e-9;speed=np.linalg.norm(v,axis=1)
  win=W[k].copy()
  if sim:
   win+=[(76.54,88),(76.54,97.54),(193.22,198.42),(192.73,198.42),(193.22,198.38),(198.445,199.5)]
   win.extend([(float(r["start"]),float(r["end"])) for r in csv.DictReader(open("../FA70_20261228/ORACLE_REASSESSMENT.csv")) if r["case"]==k])
   for a,b in np.loadtxt('ideal.txt',dtype='i8'):
    a,b=(a-o)*1e-9,(b-o)*1e-9
    win.extend([(a-1,a),(a,b),(b,b+1)])
   g=interp(t,ts,gt[:,:2],.15);ang=interp(t,ts,gy,.15)
   for i in range(4):
    u=np.load(k+'_off_pub%d.npz'%i);b=np.load('../FA69_20261228/'+k+'_A%d.npz'%i)
    checks.append(dict(case=k,slot=i,headers=np.array_equal(u['h'],b['h']),values=np.array_equal(u['x'],b['x'],equal_nan=True)))
  else:win+=[(151.5,154.5),(182.9,183.2)] if k=='l44' else [(1167.5,1169)]
  for label,(hh,p,y,vv) in tr.items():
   th=(hh-o)*1e-9;p=interp(t,th,p);vel=interp(t,th,vv)
   ok=np.isfinite(p).all(1)
   for name,mask in [('all',t>=0),('low',speed<=8),('high',speed>=25)]:
    valid=ok&mask
    if not valid.any():continue
    r=dict(case=k,output=label,group=name,n=valid.sum(),expected=mask.sum(),coverage=valid.sum()/mask.sum(),last=t[valid][-1],max_gap_ms=np.diff(hh).max()*1e-6)
    if sim:
     e=p-g;lat=-np.sin(ang)*e[:,0]+np.cos(ang)*e[:,1];valid=valid&np.isfinite(lat)
     sm=valid[1:]&valid[:-1]&(np.diff(t)<.05)
     step=np.where(sm,abs(np.diff(lat)),0)
     r.update(xy_rms_mm=rms(e[valid])*1000,lat_max_step_mm=step.max()*1000,worst_s=t[step.argmax()+1],xy_max_mm=np.linalg.norm(e[valid],axis=1).max()*1000)
    full.append(r)
   for a,b in win:
    sel=(t>=a)&(t<=b)
    if not sel.any():continue
    ix=sel&ok
    if sim:ix&=np.isfinite(g).all(1)
    u,n=axis(np.interp(a,ts,gy) if sim else np.interp(a,t,yaw))
    row=dict(case=k,output=label,start=a,end=b,n=ix.sum(),expected=sel.sum())
    if ix.sum()>=2:
     q=p[ix];l=(q-q[0])@n;el=(q-g[ix])@n if sim else l
     row.update(lat_residual_ptp_mm=np.ptp(el)*1000,ptp_mm=np.ptp(l)*1000,net_lat_mm=l[-1]*1000,net_lon_m=(q[-1]-q[0])@u,net_m=np.linalg.norm(q[-1]-q[0]),max_step_mm=abs(np.diff(el)).max()*1000,vy_median=np.median(vel[ix,1]),vy_rms=rms(vel[ix,1]),vx_min=vel[ix,0].min(),vx_max=vel[ix,0].max())
     if sim:row.update(xy_rms_mm=rms(q-g[ix])*1000,entry_lat_mm=el[0]*1000,end_lat_mm=el[-1]*1000,lon_error_change_mm=((q[-1]-q[0])-(g[ix][-1]-g[ix][0]))@u*1000,xy_max_mm=np.linalg.norm(q-g[ix],axis=1).max()*1000)
    park.append(row)
    if b-a<=10 or a in [150,1168,952.627]:start.append(row)
 save('PARKING_COMPARISON',park);save('START_STOP_COMPARISON',start);save('HIGH_SPEED_COMPARISON',full);save('OFF',checks)
def cross():
 rows=[]
 for k,o in O.items():
  for tag in ['A','S','real','hold']:
   path=Path('../FA72_20261228/'+k+'_clone.csv' if tag=='A' else k+'_'+tag+'_clone.csv')
   if not path.exists():continue
   tr=tracks(k)['D'] if tag=='A' else load(k,tag,1)
   groups=collections.defaultdict(list)
   for r in csv.DictReader(open(path)):groups[float(r['start']),float(r['end'])].append(r)
   for (a,b),rs in groups.items():
    val=lambda col:np.array([float(r[col]) for r in rs])
    h=np.array([int(r['t_ns']) for r in rs]);t=(h-o)*1e-9;n=np.array([val('normal_x')[0],val('normal_y')[0]])
    m=val('M_lat');c=val('C_lat');s=val('sigma_relative')
    d=interp(t,(tr[0]-o)*1e-9,tr[1])@n
    row=dict(case=k,tag=tag,start=a,end=b,n=len(t),first=t[0],last=t[-1],M_mm=m[-1]*1000,C_mm=c[-1]*1000,D_feedback_mm=(d[-1]-d[0]-m[-1]-c[-1])*1000,relative_mean_mm=np.mean(s)*1000,relative_end_mm=s[-1]*1000,absolute_start_mm=val('sigma_absolute')[0]*1000,absolute_end_mm=val('sigma_absolute')[-1]*1000,NDT_XYZ_mm=val('C_NDT_XYZ_lat')[-1]*1000,IMU_likelihood_other_mm=val('C_OTHER_lat')[-1]*1000)
    if k in ('fault','sim_closed'):
     g=interp(t,ts,gt[:,:2],.15)@n;err=m-(g-g[0]);eo=np.array([val('origin_online_x')[0],val('origin_online_y')[0]])@n-g[0]
     if "sigma_lon" in rs[0]:
      gl=interp(t,ts,gt[:,:2],.15)@np.array([n[1],-n[0]])
      errlon=val("M_lon")-(gl-gl[0]);sl=val("sigma_lon")
      row.update(GT_lon_mm=(gl[-1]-gl[0])*1000,M_lon_mm=val("M_lon")[-1]*1000,lon_error_rms_mm=rms(errlon)*1000,lon_sigma_end_mm=sl[-1]*1000,lon_outside_2sigma=np.mean(abs(errlon)>2*sl+1e-10))
     row.update(gt_mm=(g[-1]-g[0])*1000,M_error_rms_mm=rms(err)*1000,entry_mm=eo*1000,revised_mm=(eo+c[-1])*1000,outside_2sigma=np.mean(abs(err)>2*s+1e-10))
    rows.append(row)
 save('CROSS_TIME_COMPARISON',rows)
if __name__=='__main__':score();cross()
