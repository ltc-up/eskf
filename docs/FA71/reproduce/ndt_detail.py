import sys,mmap,csv,collections,json
import numpy as np,yaml
from analyze_full import D,ORIG,records,index,J,rear,setup_axes,axis_at,Writer
from windows71 import W,matches
sys.path.insert(0,str(D.parent/'FA70_20261228'))
from analyze import ts,gt,interp
setup_axes()
fields=['case','model','measurement_t_s','receive_t_s','event_id','slot','ndt_x','ndt_y','ndt_lat_error_m','prior_lat_innovation_m','lat_gain','lat_correction_m','nis','var0','var1']
w=Writer('NDT_DETAILS.csv',fields)
agg=collections.defaultdict(list)
def emit(k,model,t,rx,e,slot,z,r,kg,dp,nis,v0,v1,n):
 err=float('nan')
 if k in ('sim_closed','fault'):
  g=interp(np.array([t]),ts,gt[:,:2],.15)[0]
  err=float(n[:2]@(z-g))
 v=dict(case=k,model=model,measurement_t_s=t,receive_t_s=rx,event_id=e,slot=slot,ndt_x=z[0],ndt_y=z[1],
        ndt_lat_error_m=err,prior_lat_innovation_m=float(n[:2]@r[:2]),lat_gain=float(kg),
        lat_correction_m=float(dp),nis=float(nis),var0=float(v0),var1=float(v1))
 w.row(**v)
 for key in matches(k,rx if model=='B27' else t):agg[(*key,model)].append(v)
for k,o in ORIG.items():
 lever=np.array(yaml.safe_load((D/f'{k}.yaml').read_text())['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3])
 with open(D/f'{k}_eskf.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for et,a,b in index(buf):
   rs=list(records(buf,a,b))
   for _,_,t,e,tx,et,kind,m in rs:
    if kind!='ESKF_UPD:LIDAR' or not m['status'][0,0]:continue
    if not np.allclose(m['P1'],rs[-1][-1]['P1'],rtol=1e-11,atol=1e-13):continue
    sec=(et-o)*1e-9;n=axis_at(k,sec);j=n@J(m['R0'],lever)
    z=rear(m['x0'],m['R0'],lever)[:2]+m['r'][:2,0]
    kg=j@m['K'];dp=n@(rear(m['x1'],m['R1'],lever)-rear(m['x0'],m['R0'],lever))
    j1=n@J(m['R1'],lever)
    emit(k,'ESKF',sec,sec,e,0,z,m['r'].ravel(),kg[:3]@n,float(dp),m['status'][0,1],j@m['P0']@j,j1@m['P1']@j1,n)
 with open(D/f'{k}_prod.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for _,_,t,e,tx,et,kind,m in records(buf):
   if kind!='PROD_UPD:pose':continue
   sec=(et-o)*1e-9;rx=(t-o)*1e-9;n=axis_at(k,rx);n6=np.r_[n[:2],np.zeros(4)]
   kg=n6@m['K'];r=m['r'].ravel();dp=n6@(m['x1']-m['x0']).ravel()
   emit(k,'B27',sec,rx,0,int(m['status'][0,0]),m['y'][:2,0],r,kg[:2]@n[:2],dp,
      r@np.linalg.solve(m['S'],r),n6@m['P0']@n6,n6@m['P1']@n6,n)
w.close()
rows=[]
for (k,a,b,model),v in agg.items():
 # Production scan corrections are summed over actual substeps, by physical scan Header.
 by=collections.defaultdict(list)
 for r in v:by[r['measurement_t_s']].append(r)
 r=list(by.values());err=np.array([z[0]['ndt_lat_error_m'] for z in r]);err=err[np.isfinite(err)]
 corr=np.array([sum(s['lat_correction_m'] for s in z) for z in r])
 gain=np.array([s['lat_gain'] for s in v]);nis=np.array([s['nis'] for s in v])
 lag=float(np.corrcoef(err[:-1],err[1:])[0,1]) if len(err)>2 and np.std(err)>0 else float('nan')
 rows.append(dict(case=k,start=a,end=b,model=model,steps=len(v),scans=len(r),
   ndt_lat_mean_mm=float(err.mean()*1000) if len(err) else '',ndt_lat_rms_mm=float(np.sqrt(np.mean(err**2))*1000) if len(err) else '',
   ndt_lat_lag1=lag,mean_lat_gain=float(gain.mean()),nis_median=float(np.median(nis)),
   scan_correction_net_mm=float(corr.sum()*1000),scan_correction_abs_mm=float(abs(corr).sum()*1000)))
with open(D/'NDT_REFERENCE_SUMMARY.csv','w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
