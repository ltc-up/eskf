import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.integrate import cumulative_trapezoid
from scipy.ndimage import uniform_filter1d
U=Path(sys.argv[1]); F=U.parent/'fa17_autoeagle_main_loop44.jc4ccDGK'
S=np.load(U/'A.npz'); t=S['t']; x=S['x']; u=np.load(U/'epochs_all-usable.npz')['t']
g=np.load(F/'vectornav_raw.npz'); gt=np.rint(g['gps1__timestamp']*1e9).astype('i8')-75000000
i=np.searchsorted(gt,u); assert np.array_equal(gt[i],u)
def at(t,v): return np.column_stack([np.interp(u-u[0],t-u[0],a) for a in v.T])
r=at(t,x[:,3:7]); R=Rotation.from_quat(r); w=at(t,x[:,10:13]); vb=at(t,x[:,7:10])
gps=g['gps1__velned'][i][:,[1,0,2]]*[1,1,-1]
gpsv=np.linalg.norm(gps[:,:2],axis=1)
f=U/'event_trace.csv'; m=np.loadtxt(f,delimiter=',',skiprows=1,dtype='U10',usecols=0)=='KISTLER'
kt=np.loadtxt(f,delimiter=',',skiprows=1,dtype='i8',usecols=1)[m]
z=np.loadtxt(f,delimiter=',',skiprows=1,usecols=[39,40,43,44,50])[m]
vs=[]; valid=np.ones(len(u),bool)
for j in range(2):
 k=(z[:,2+j]==1)&(z[:,4]==1); s=kt[k]; q=s.argsort(); s=s[q]; assert np.all(np.diff(s)>0)
 ix=np.searchsorted(s,u).clip(1,len(s)-1)
 valid &= (u>=s[0])&(u<=s[-1])&(s[ix]-s[ix-1]<20_000_000)
 vs.append(at(s,z[k,j][q,None])[:,0])
kb=np.c_[np.array(vs).T-np.cross(w,[3.066,0,.189])[:,:2],vb[:,2]]
la=np.cross(w,[3.247,0,.583])
sp={n:np.linalg.norm(R.apply(v+la)[:,:2],axis=1) for n,v in [('A',vb),('K',kb)]}
# Use centered 200 ms GPS neighbors to estimate the local speed derivative; do not bridge gaps.
du=(u[2:]-u[:-2])*1e-9
acc=np.r_[np.nan,(gpsv[2:]-gpsv[:-2])/du,np.nan]
clean=np.r_[False,(np.diff(u)[:-1]<250_000_000)&(np.diff(u)[1:]<250_000_000),False]
wins=json.load(open(U/'windows.json'))
lap=np.full(len(u),-1)
for n,(l,h) in enumerate(wins.values()):lap[(u>=l)&(u<h)]=n
fast=clean&valid&(lap>=0)&(gpsv>30)
straight=fast&(abs(w[:,2])<.03)
ages={'fast':fast,'straight':straight,'steady_straight':straight&(abs(acc)<1.0)}
def rms(x): return np.sqrt(np.mean(x*x))
with open('heldout_speed.csv','w') as f:
 wr=csv.writer(f); wr.writerow(['scope','source','lap','n','mean_delta_mps','raw_rmse','constant_rmse','scale_rmse','time_rmse','scale_time_rmse','constant_mps','scale_fraction','equiv_time_s','joint_scale','joint_time_s'])
 for name,mask in ages.items():
  for source,v in sp.items():
   d=gpsv-v
   for i in range(8):
    train=mask&(lap!=i); test=mask&(lap==i)
    if min(train.sum(),test.sum())<4: continue
    mats=[np.ones((len(v),1)),v[:,None],acc[:,None],np.c_[v,acc]]
    vals=[np.linalg.lstsq(mat[train],d[train],rcond=None)[0] for mat in mats]
    wr.writerow([name,source,i,test.sum(),d[test].mean(),rms(d[test]),*[rms(d[test]-mat[test]@b) for mat,b in zip(mats,vals)],*[x for b in vals for x in b]])
with open('heldout_summary.csv','w') as f:
 rows=list(csv.DictReader(open('heldout_speed.csv'))); wr=csv.writer(f)
 wr.writerow(['scope','source','laps','n','mean_delta_equal_lap','raw_rmse','constant_rmse','scale_rmse','time_rmse','scale_time_rmse','scale_min','scale_max','joint_time_min_ms','joint_time_max_ms'])
 for name in ages:
  for source in sp:
   rr=[r for r in rows if r['scope']==name and r['source']==source]
   vals=lambda k:np.array([float(r[k]) for r in rr])
   wr.writerow([name,source,len(rr),int(sum(vals('n'))),np.mean(vals('mean_delta_mps')),*[rms(vals(c)) for c in ['raw_rmse','constant_rmse','scale_rmse','time_rmse','scale_time_rmse']],min(vals('scale_fraction')),max(vals('scale_fraction')),min(vals('joint_time_s'))*1e3,max(vals('joint_time_s'))*1e3])
# Seal the main exploratory conclusion against mixed-state windows. All samples in each window
# must be in same lap, fast, and separated by no source gaps above 20 ms.
grid=np.arange(wins['lap0'][0],wins['lap7'][1],10_000_000,dtype='i8')
ar=np.column_stack([np.interp(grid-grid[0],t-grid[0],a) for a in x.T]); ra=Rotation.from_quat(ar[:,3:7])
yaw=np.unwrap(ra.as_euler('xyz')[:,2]); gl=np.full(len(grid),-1)
for n,(l,h) in enumerate(wins.values()):gl[(grid>=l)&(grid<h)]=n
with open('full_window_scales.csv','w') as f:
 wr=csv.writer(f);wr.writerow(['mode','ms','scope','windows','lon_mean_mm','lon95_mm','lat_mean_mm','lat95_mm','xy95_mm'])
 for mode in ('A','B','C20','Seed'):
  o=np.load(U/(mode+'.npz')); sx=o['x']; st=o['t']
  ix=np.searchsorted(st,grid).clip(1,len(st)-1); good=(grid>=st[0])&(grid<=st[-1])&(st[ix]-st[ix-1]<=20_000_000)
  interp=lambda z:np.column_stack([np.interp(grid-grid[0],st-grid[0],a) for a in z.T])
  q=interp(sx[:,:2])-cumulative_trapezoid(interp(Rotation.from_quat(sx[:,3:7]).apply(sx[:,7:10])[:,:2]),dx=.01,axis=0,initial=0)
  for h in (1,2,5,10,20,50,100,200,500):
   theta=(yaw[:-h]+yaw[h:])*.5; d=q[h:]-q[:-h]; c,s=np.cos(theta),np.sin(theta)
   e=np.c_[d[:,0]*c+d[:,1]*s,-d[:,0]*s+d[:,1]*c,np.linalg.norm(d,axis=1)]*1e3
   for scope,qual in [('fast',ar[:,7]>30),('fast_straight',(ar[:,7]>30)&(abs(ar[:,12])<.03)),('fast_turn',(ar[:,7]>30)&(abs(ar[:,12])>.08))]:
    inv=np.r_[0,np.cumsum(~(good&qual))]; valid=(inv[h+1:]==inv[:-h-1])&(gl[:-h]==gl[h:])&(gl[:-h]>=0)
    y=e[valid&(np.arange(len(valid))%h==0)]
    if len(y):wr.writerow([mode,h*10,scope,len(y),y[:,0].mean(),np.percentile(abs(y[:,0]),95),y[:,1].mean(),np.percentile(abs(y[:,1]),95),np.percentile(y[:,2],95)])

