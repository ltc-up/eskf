"""NDT scan-level diagnostics on finalized physical events; no filter modifications."""
import csv,struct,mmap,collections,math
import numpy as np
from clone_diag import D,E,ORIG,tracefile,index,records,config,jrear
from measure import write,ts,gt,interp

def ingress(k):
 out={}
 with open(E.parent/'FA68_20261227'/f'{k}.in','rb') as f:
  while h:=f.read(24):
   rx,t,typ,n=struct.unpack('<qqii',h);f.seek(n,1)
   if typ==7:out[t]=rx
 return out

def main():
 scans=[];stats=[]
 for k,o in ORIG.items():
  groups=collections.defaultdict(list)
  for r in csv.DictReader(open(D/f'{k}_clone.csv')):groups[(float(r['start']),float(r['end']))].append(r)
  info={}
  for win,rr in groups.items():
   info[win]=(np.array([int(r['t_ns']) for r in rr],dtype='i8'),np.array([[float(r['origin_revised_x']),float(r['origin_revised_y'])] for r in rr]),np.array([float(rr[0]['normal_x']),float(rr[0]['normal_y'])]))
  rx=ingress(k);l=config(k);events=[]
  with open(tracefile(k),'rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
   for et,a,b in index(buf):
    rel=(et-o)*1e-9;wins=[w for w in groups if w[0]<=rel<=w[1]]
    if not wins:continue
    rs=list(records(buf,a,b))
    for _,_,t,e,tx,_,kind,m in rs[:-1]:
     if kind!='ESKF_UPD:LIDAR' or not m['status'][0,0]:continue
     z=(m['x0'][0]-m['R0']@l)[:2]+m['r'][:2,0];J=jrear(m['R0'],l)
     for w in wins:
      hh,cc,n=info[w];i=int(np.searchsorted(hh,et));i=min(i,len(hh)-1)
      # Nearest published frontier for descriptive comparison only, not the pre-update information set.
      if i>0 and et-hh[i-1]<hh[i]-et:i-=1
      cn=cc[i] if abs(int(hh[i])-et)<=20000000 else np.full(2,np.nan)
      row=dict(case=k,start=w[0],end=w[1],event_id=e,tx=tx,measurement_ns=et,receive_ns=rx.get(et,''),ndt_x=z[0],ndt_y=z[1],prior_innovation_lat_m=float(n@m['r'][:2,0]),gain_lat_xyz=float(n@(J@m['K'])[:,:3]@np.r_[n,0.]),update_lat_mm=float(n@((m['x1'][0]-m['R1']@l)[:2]-(m['x0'][0]-m['R0']@l)[:2])*1000),ndt_minus_revised_post_lat_mm=float(n@(z-cn)*1000),nis=float(m['status'][0,1]))
      for j,v in enumerate(n@J@m['K']):row[f'gain_col_{j}']=float(v)
      if k in ('sim_closed','fault'):
       g=interp(np.array([rel]),ts,gt[:,:2],.15)[0];row['ndt_gt_lat_mm']=float(n@(z-g)*1000)
      scans.append(row)
 write('NDT_SCAN_DIAGNOSTICS.csv',scans)
 # Marginal empirical coverage is descriptive: correlated time samples are not independent trials.
 relrows=list(csv.DictReader(open(D/'MATCHED_EVENTS.csv')));cross={(r['case'],r['start'],r['end'],r['t_ns']):float(r['sigma_relative_m']) for r in csv.DictReader(open(D/'CROSS_COVARIANCE.csv'))}
 for k in ('sim_closed','fault'):
  by=collections.defaultdict(list)
  for r in relrows:
   if r['case']!=k or not r['motion_error_lat_mm']:continue
   sig=cross[(k,r['start'],r['end'],r['t_ns'])];err=float(r['motion_error_lat_mm'])*.001
   if sig>1e-7:by[(r['start'],r['end'])].append((err,sig))
  for (a,b),v in by.items():
   x=np.array(v);z=x[:,0]/x[:,1]
   stats.append(dict(case=k,start=a,end=b,n=len(z),mean_relative_nees_1d=float(np.mean(z*z)),coverage_1sigma=float(np.mean(abs(z)<=1)),coverage_2sigma=float(np.mean(abs(z)<=2)),coverage_3sigma=float(np.mean(abs(z)<=3)),mean_sigma_mm=float(x[:,1].mean()*1000),relative_error_rms_mm=float(np.sqrt(np.mean(x[:,0]**2))*1000)))
 write('STATISTICAL_CHECKS.csv',stats)
if __name__=='__main__':main()
