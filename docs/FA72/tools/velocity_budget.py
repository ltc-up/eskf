"""Finalized physical-history velocity ledger, separate from publication ledger."""
import csv,mmap,collections
import numpy as np
from scipy.spatial.transform import Rotation
from clone_diag import D,ORIG,config,tracefile,records,index,skew,W
from measure import write

def rv(x,R,w,l):return x[1]-R@np.cross(w-x[2],l)
def jv(x,R,w,l):
 j=np.zeros((3,15));j[:,3:6]=np.eye(3);j[:,6:9]=-R@skew(np.cross(w-x[2],l));j[:,9:12]=-R@skew(l);return j

def main():
 fields=['case','start','end','t_s','event_id','tx','source','accepted','vy_before_mps','vy_after_mps','lat_v_delta_mps','lat_p_delta_mm','imu_lat_v_delta_mps','lever_lat_v_delta_mps','gravity_lat_dv_mps','accel_bias_lat_dv_mps','remaining_lat_dv_mps','held_omega_switch_lat_dv_mps','omega_inferred','nis','roll_rad','pitch_rad','yaw_rad']+[f'{name}_{i}' for name in ('d_bg','d_ba') for i in range(3)]+[f'lat_v_col_{i}_mps' for i in range(6)]
 sums=collections.defaultdict(lambda:collections.defaultdict(float))
 with (D/'VELOCITY_BUDGET.csv').open('w',newline='') as f:
  wr=csv.DictWriter(f,fieldnames=fields);wr.writeheader()
  for k,wins in W.items():
   l=config(k);o=ORIG[k];norms={}
   for row in csv.DictReader(open(D/f'{k}_clone.csv')):
    win=(float(row['start']),float(row['end']))
    if win not in norms:norms[win]=np.array([float(row['normal_x']),float(row['normal_y']),0.])
   omega=None;prev_t=None
   with open(tracefile(k),'rb') as fi,mmap.mmap(fi.fileno(),0,access=mmap.ACCESS_READ) as buf:
    for et,a,b in index(buf):
     t=(et-o)*1e-9;active=[w for w in wins if w in norms and w[0]<=t<=w[1]]
     if not active:continue
     if prev_t is not None and t-prev_t>.2:omega=None
     for _,_,_,eid,tx,_,kind,m in records(buf,a,b):
      oldomega=omega
      if kind=='ESKF_PRED':
       dt=float(m['F'][0,3]);
       if dt<=0:continue
       omega=Rotation.from_matrix(m['R0'].T@m['R1']).as_rotvec()/dt+m['x0'][2];source='IMU';accepted=1
      elif kind.startswith('ESKF_UPD:'):
       if omega is None:continue
       source=kind.split(':',1)[1];accepted=int(m['status'][0,0]);dt=0.
      else:continue
      x0,x1,R0,R1=(m[z] for z in ('x0','x1','R0','R1'));v0=rv(x0,R0,omega,l);v1=rv(x1,R1,omega,l)
      angles=Rotation.from_matrix(R1).as_euler('xyz')
      for win in active:
       n=norms[win];dv=float(n@(v1-v0));vi=float(n@(x1[1]-x0[1]));dp=float(n@((x1[0]-R1@l)-(x0[0]-R0@l)))
       grav=float(n@np.array([0.,0.,-9.80665])*dt);ba=float(n@(-R0@x0[3])*dt)
       switch=float(n@(rv(x0,R0,omega,l)-rv(x0,R0,oldomega,l))) if oldomega is not None and kind=='ESKF_PRED' else 0.
       row=dict(case=k,start=win[0],end=win[1],t_s=t,event_id=eid,tx=tx,source=source,accepted=accepted,vy_before_mps=float((R0.T@v0)[1]),vy_after_mps=float((R1.T@v1)[1]),lat_v_delta_mps=dv,lat_p_delta_mm=dp*1000,imu_lat_v_delta_mps=vi,lever_lat_v_delta_mps=dv-vi,gravity_lat_dv_mps=grav,accel_bias_lat_dv_mps=ba,remaining_lat_dv_mps=dv-grav-ba,held_omega_switch_lat_dv_mps=switch,omega_inferred=1,**dict(zip(('roll_rad','pitch_rad','yaw_rad'),angles)))
       for j in range(3):row[f'd_bg_{j}']=float(x1[2,j]-x0[2,j]);row[f'd_ba_{j}']=float(x1[3,j]-x0[3,j])
       if kind.startswith('ESKF_UPD:'):
        row['nis']=float(m['status'][0,1]);K=m['K'];r=m['r'].ravel()
        if accepted and K.size:
         for i,v in enumerate((n@jv(x0,R0,omega,l)@K)*r):row[f'lat_v_col_{i}_mps']=float(v)
       wr.writerow(row);s=sums[(k,*win,source)];s['events']+=1;s['accepted']+=accepted;s['lat_dv']+=dv;s['lat_dp_mm']+=dp*1000;s['abs_lat_dv']+=abs(dv)
     prev_t=t
 write('VELOCITY_BUDGET_SUMMARY.csv',[dict(case=k,start=a,end=b,source=src,**v) for (k,a,b,src),v in sums.items()])
if __name__=='__main__':main()
