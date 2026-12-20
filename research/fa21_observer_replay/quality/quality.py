import numpy as np,os,csv,json
from pathlib import Path
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
P=Path(os.environ.get('FA20',Path(__file__).resolve().parents[2]/'fa20_98GjKQGV'))
G=next(P.parent.glob('fa17_auto*'))
D=np.load(P/'B.npz');T=D['t'];X=D['x']
A=np.load(P/'NDT.npz');N=A['t'];Y=A['x']
wins=json.load(open(P/'windows.json'));seg=next(csv.DictReader(open(P/'segments.csv')));l,h=map(int,(seg['start_ns'],seg['end_ns']))
r=np.load(G/'vectornav_raw.npz');t=np.rint(r['gps1__timestamp']*1e9).astype('i8')-75000000;g=np.genfromtxt(G/'gps44.csv',delimiter=',',names=True)
s=np.rint(g['timestamp']*1e9).astype('i8');i=np.searchsorted(s,t).clip(1,len(s)-1);i-=abs(s[i-1]-t)<abs(s[i]-t)
pos=np.c_[g['ant1_enu_x'],g['ant1_enu_y']][i];v=r['gps1__velned'][:,[1,0]];tow=r['gps1__tow']*1e-9
def interp(t0,x,t1):return np.stack([np.interp(t1-t0[0],t0-t0[0],a) for a in x.T],1)
def norm(x):return np.linalg.norm(x,axis=1)
def ant(x):return x[:,:2]+Rotation.from_quat(x[:,3:7]).apply([3.247,0,.583])[:,:2]
def q(x):return np.percentile(x,95)
b=interp(T,ant(X),t);n=interp(N,ant(Y),t)
dp=np.diff(pos,axis=0)-.5*(v[1:]+v[:-1])*np.diff(tow)[:,None]
m=np.flatnonzero((t>=l-2500000000)&(t<=h+2500000000))
with open('edges.csv','w') as f:
 w=csv.writer(f);w.writerow('ns fix east_B_minus_GPS north_B_minus_GPS gps_step_minus_doppler ndt_step_minus_doppler b_step_minus_doppler posu dt_header_ms dt_tow_ms'.split())
 for j in m:
  d=.5*(v[j]+v[j-1])*(tow[j]-tow[j-1]);w.writerow([t[j],r['gps1__fix'][j],*(b[j]-pos[j]),np.linalg.norm(dp[j-1]),np.linalg.norm(n[j]-n[j-1]-d),np.linalg.norm(b[j]-b[j-1]-d),np.linalg.norm(r['gps1__posu'][j,:2]),(t[j]-t[j-1])/1e6,(tow[j]-tow[j-1])*1e3])
print('GPS2 fixes',np.unique(r['gps2__fix'][(r['gps2__timestamp']>l/1e9)&(r['gps2__timestamp']<h/1e9)]))
profiles=list(csv.DictReader(next((P/'ndt_logs').glob('*.csv')).open()));a=lambda k:np.array([float(z[k]) for z in profiles])
assert np.array_equal(N,np.array([int(z['sensor_stamp_ns']) for z in profiles]))
matches=list(csv.DictReader(open(P/'match.csv')))
bad=(a('success')==0)|(a('converged')==0)
from collections import Counter
print(Counter((p['exit_reason'],u['fused'],p['measurement_valid']) for p,u,z in zip(profiles,matches,bad) if z))
print('cov vs fit max',max(abs(a('cov_x')-a('pcl_fit_score'))),'bad cov range',np.percentile(a('cov_x')[bad],[0,50,100]))
with open('failures.csv','w') as f:
 w=csv.writer(f);w.writerow('ns exit valid fused iterations fitness cov_x cov_yaw seed_dt_ms body_dx body_dy'.split())
 for p,u,z in zip(profiles,matches,bad):
  if z:w.writerow([p['sensor_stamp_ns'],p['exit_reason'],p['measurement_valid'],u['fused'],*[p[k] for k in ['iterations','pcl_fit_score','cov_x','cov_yaw','seed_dt_ms','corr_body_x','corr_body_y']]])
g1=np.load(P/'epochs_all-usable.npz');gt=g1['t']
ref=interp(T,X[:,:2],np.array([l,h]))
with open('laps.csv','w') as f:
 w=csv.writer(f);w.writerow('lap start_ns end_ns n_G1 B_rmse NDT_rmse mean_east mean_north speedmean seedmatch95 fit50 fit95 it95 bad interval_max seed_dt_abs95 roll_sd pitch_sd ndt_minus_B_increment95 gps_tow_jitter95ms'.split())
 for key,(lo,hi) in wins.items():
  j=np.where((T>=lo)&(T<hi))[0];u,z=T[j[cKDTree(X[j,:2]).query(ref)[1]]];assert z>u
  if key=='lap4':u,z=l,h
  mask=(N>=u)&(N<=z);sel=(gt>=u)&(gt<=z);r0=(t>=u)&(t<=z)
  inc=np.diff(Y[mask,:2]-interp(T,X[:,:2],N[mask]),axis=0)
  w.writerow([key,u,z,sel.sum(),*[np.sqrt(np.mean(norm(g1[k][sel])**2)) for k in ['B','NDT']],*g1['B'][sel].mean(0),g1['speed'][sel].mean(),q(np.hypot(a('corr_body_x'),a('corr_body_y'))[mask]),np.median(a('pcl_fit_score')[mask]),q(a('pcl_fit_score')[mask]),q(a('iterations')[mask]),sum(bad&mask),max(np.diff(N[mask]))*1e-6,q(abs(a('seed_dt_ms')[mask])),a('ndt_roll')[mask].std(),a('ndt_pitch')[mask].std(),q(norm(inc)),q(abs(np.diff(t[r0])*1e-6-np.diff(tow[r0])*1000))])
from matplotlib import pyplot as plt
refq=Rotation.from_quat(np.column_stack([g[k][i] for k in ('base_qx','base_qy','base_qz','base_qw')]))
rxy=refq.apply([3.247,0,.583])[:,:2]
def angle(u,v):return np.degrees(np.arctan2(u[:,0]*v[:,1]-u[:,1]*v[:,0],(u*v).sum(1)))
fwd=refq.apply([1,0,0])[:,:2];heading=interp(T,Rotation.from_quat(X[:,3:7]).apply([1,0,0])[:,:2],t)
jb=np.searchsorted(t,gt);assert (t[jb]==gt).all()
br=interp(T,X[:,:2],t)-pos+rxy
print('closure',abs(br[jb]-g1['B']).max())
arm=rxy-interp(T,ant(X)-X[:,:2],t)
rm=lambda x:np.mean(norm(x)**2)**.5
with open('antenna.csv','w') as f:
 w=csv.writer(f);w.writerow('group count B_base B_antenna NDT_base NDT_antenna arm_diff_RMS ref_course_angle50 B_course_angle50 ref_course_angle95 B_course_angle95'.split())
 for key,(u,z) in {'segment':(l,h),'all':(gt.min(),gt.max()),'selected':(gt.min(),wins['lap2'][1]),**wins}.items():
  mask=(gt>=u)&(gt<=z);j=jb[mask]
  w.writerow([key,len(j),rm(br[j]),rm(b[j]-pos[j]),rm(g1['NDT'][mask]),rm(n[j]-pos[j]),rm(arm[j]),*[np.percentile(abs(angle(d[j],v[j])),p) for p in [50,95] for d in [fwd,heading]]])
j=jb[(gt>=l)&(gt<=h)]
print('quality',np.unique(r['gps1__fix'][j]),np.percentile(norm(r['gps1__posu'][j,:2]),[0,50,100]),'Doppler step 95',q(norm(dp[j[:-1]])))
print('VN',[(k,np.count_nonzero(x==0),len(x)) for k in ['ins__poslla','common__position'] for x in [r[k][(r[k.split('__')[0]+'__timestamp']>=l/1e9)&(r[k.split('__')[0]+'__timestamp']<=h/1e9),0]]])
fig,ax=plt.subplots(2,1,sharex=True,figsize=(10,5));j=jb[(gt>=l-7e9)&(gt<=h+7e9)]
for a0,series in zip(ax,[[('B vs derived base',norm(br)),('B vs GPS antenna',norm(b-pos)),('lever discrepancy',norm(arm))],[('reference yaw minus GPS course',angle(v,fwd)),('B yaw minus GPS course',angle(v,heading))]]):
 for label,x in series:a0.scatter((t[j]-l)*1e-9,x[j],s=8,label=label)
 a0.legend();a0.axvspan(0,(h-l)*1e-9,alpha=.08);a0.grid(alpha=.2)
ax[0].set_ylabel('m');ax[1].set_ylabel('degrees');ax[1].set_xlabel('seconds from start of lap 4 anomaly');fig.tight_layout();fig.savefig('antenna.png',dpi=160)
j=jb[(gt>=l)&(gt<=h)];u=r['gps1__poslla'][j];raw=np.diff(u[:,:2],axis=0)[:,::-1]*[101370,110765]
print('raw LLA local-scale vs archived antenna step max m',max(norm(raw-np.diff(pos[j],axis=0))))
print('GPS2 fix counts',np.unique(r['gps2__fix'][(r['gps2__timestamp']>=l/1e9)&(r['gps2__timestamp']<=h/1e9)],return_counts=True))
print('segment pose',np.percentile(np.abs(a('seed_dt_ms')[(N>=l)&(N<=h)]),[50,95,100]))
for k in ['attitude__attitude_quality','ins__ins_mode','common__ins_gps_error']:
 tt=r[k.split('__')[0]+'__timestamp'];print(k,np.unique(r[k][(tt>=l/1e9)&(tt<=h/1e9)],return_counts=True))
mapfile=Path((P/'map.sha256').read_text().strip().split('  ',1)[1])
with mapfile.open('rb') as f:
 while f.readline().strip()!=b'DATA binary':
  if f.tell()>5000:raise ValueError()
 offset=f.tell()
points=np.memmap(mapfile,dtype='<f4',mode='r',offset=offset).reshape(-1,3)
path=X[(T>=l)&(T<=h),:3][::25]
mi=path.min(0)-35;ma=path.max(0)+35
near=[]
for c in np.array_split(points,100):
 near.append(c[(c[:,0]>=mi[0])&(c[:,0]<=ma[0])&(c[:,1]>=mi[1])&(c[:,1]<=ma[1])])
near=np.concatenate(near);tree=cKDTree(near[:,:2])
with open('geometry.csv','w') as f:
 w=csv.writer(f);w.writerow('base_x base_y count30m vertical_span_5_95m above_1m occupied_10deg_sectors'.split())
 for p in path:
  x=near[tree.query_ball_point(p[:2],30)]-p
  above=x[x[:,2]>1];w.writerow([*p[:2],len(x),np.ptp(np.percentile(x[:,2],[5,95])),len(above),len(np.unique(np.floor(np.arctan2(above[:,1],above[:,0])*18/np.pi)))])
print('map geometry min median max',np.percentile(np.loadtxt('geometry.csv',delimiter=',',skiprows=1)[:,2:],[0,50,100],axis=0))
yaw=np.pi/2-np.unwrap(np.deg2rad(r['attitude__ypr'][:,0]));y=np.interp(t[j]/1e9,r['attitude__timestamp'],yaw)
print('VN raw vs derived ref yaw abs deg',np.percentile(abs(angle(np.c_[np.cos(y),np.sin(y)],fwd[j])),[50,95,100]))
with open('antenna_modes.csv','w') as f:
 w=csv.writer(f);w.writerow('mode scope n xy_rmse_m'.split())
 for mode in ['A','B','C20','C50','NDT','Seed']:
  d=np.load(P/(mode+'.npz'));x=interp(d['t'],ant(d['x']),gt)-pos[jb]
  for key,(u,z) in {'segment':(l,h),'all':(gt.min(),gt.max()),'selected':(gt.min(),wins['lap2'][1]),**wins}.items():
   mask=(gt>=u)&(gt<=z);w.writerow([mode,key,sum(mask),rm(x[mask])])
