from pathlib import Path
import struct,csv,collections,json
import numpy as np
import yaml
D=Path(__file__).resolve().parent
ORIG=dict(sim_closed=1798110232532066000,fault=1798110232532066000,l44=1763205419863639180,l7=1791984957733924379)
def read(path):
 with open(path,'rb') as f:
  def unpack(fmt):return struct.unpack(fmt,f.read(struct.calcsize(fmt)))
  def string():return f.read(unpack('<I')[0]).decode()
  while True:
   b=f.read(32)
   if not b:break
   if len(b)!=32:raise ValueError('truncated header')
   t,e,tx,et=struct.unpack('<qQQq',b);kind=string();n=unpack('<I')[0];m={}
   for _ in range(n):
    k=string();r,c=unpack('<ii');data=f.read(r*c*8)
    if len(data)!=r*c*8:raise ValueError('truncated matrix')
    m[k]=np.frombuffer(data,dtype='<f8').reshape(r,c)
   yield t,e,tx,et,kind,m
def skew(v):
 x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
def J(R,l):
 return np.column_stack((np.eye(3),np.zeros((3,3)),R@skew(l),np.zeros((3,6))))
def rear(x,R,l):return x[0]-R@l
def write(path,rows):
 if not rows:return
 with open(path,'w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def final_events(path):
 committed={};pending=collections.defaultdict(list);step={}
 for rec in read(path):
  t,e,tx,et,k,m=rec
  if k=='TX_COMMIT' or k=='TX_ABORT':
   if k=='TX_COMMIT':
    for eid,rs in pending.items():committed[eid]=rs
   pending.clear()
  elif e:
   pending[e].append(rec)
 # A suffix transaction may begin outside the trace range and only traced events are retained.
 return sorted(committed.values(),key=lambda rs:(rs[-1][3],rs[-1][1]))
def main():
 allrows=[];parts=[];summ=[];prodrows=[]
 for k,o in ORIG.items():
  cfg=yaml.safe_load((D/f'{k}.yaml').read_text())['/**']['ros__parameters']
  lever=np.array(cfg['extrinsics']['imu_bosch'][:3])
  a=np.load(D.parent/'FA69_20261228'/f'{k}_A0.npz')
  # Fixed entry axis, rear heading from Raw at first captured physical time.
  from scipy.spatial.transform import Rotation
  h=a['h']; idx=np.searchsorted(h,o+int((192.6 if k in ('sim_closed','fault') else 154.9 if k=='l44' else 1001)*1e9))
  yaw=Rotation.from_quat(a['x'][min(idx,len(h)-1),3:7]).as_euler('ZYX')[0]
  n=np.array([-np.sin(yaw),np.cos(yaw),0.])
  events=final_events(D/f'{k}_eskf.bin')
  nstep=0; maxerr=0.;maxupd=0.;minp=float('inf')
  for records in events:
   if not records[-1][4].startswith('ESKF_STEP:'):continue
   nstep+=1
   for t,e,tx,et,kind,m in records:
    if kind.startswith('ESKF_PRED'):
     p0,p1,F,G,Q=m['P0'],m['P1'],m['F'],m['G'],m['Q']
     pred=F@p0@F.T+G@Q@G.T
     err=np.max(abs(pred-p1));maxerr=max(maxerr,err)
     j0=n@J(m['R0'],lever);j1=n@J(m['R1'],lever)
     x0,x1=m['x0'],m['x1']
     b=j1@F; bq=j1@G
     names=['p','v','theta','bg','ba']
     contributions={}
     for i,ni in enumerate(names):
      for j in range(i,5):
       nj=names[j];ii=slice(3*i,3*i+3);jj=slice(3*j,3*j+3)
       contributions[ni+'_'+nj]=float(b[ii]@p0[ii,jj]@b[jj]*(1 if i==j else 2))
     for i,ni in enumerate(['gyro','accel','bg_rw','ba_rw']):
      ii=slice(3*i,3*i+3);contributions['Q_'+ni]=float(bq[ii]@Q[ii,ii]@bq[ii])
     var0=float(j0@p0@j0);var1=float(j1@p1@j1)
     recvar=sum(contributions.values());minp=min(minp,var1)
     parts.append(dict(case=k,event_id=e,tx=tx,t_s=(et-o)*1e-9,kind='ESKF_PRED',var0=var0,var1=var1,
       delta_var=var1-var0,reconstruction_error=recvar-var1,matrix_max_error=err,
       rear_lat_delta_m=float(n@(rear(x1,m['R1'],lever)-rear(x0,m['R0'],lever))),**contributions))
    elif kind.startswith('ESKF_UPD:'):
     source=kind.split(':',1)[1];p0,p1=m['P0'],m['P1'];H,R,r,S,K=m['H'],m['R'],m['r'],m['S'],m['K']
     accepted=bool(m['status'][0,0]);j=n@J(m['R0'],lever)
     kg=j@K if K.size else np.empty(0);rr=r.ravel()
     dx=float(n@(rear(m['x1'],m['R1'],lever)-rear(m['x0'],m['R0'],lever)))
     lin=float(kg@rr) if kg.size else float('nan')
     if S.size and K.size:
      maxupd=max(maxupd,float(np.max(abs(K-np.linalg.solve(S,H@p0).T))))
     row=dict(case=k,ledger='committed_replay_invocation',event_id=e,tx=tx,t_s=(et-o)*1e-9,source=source,
       accepted=accepted,nis=m['status'][0,1],var0=float(j@p0@j),
       var1=float((n@J(m['R1'],lever))@p1@(n@J(m['R1'],lever))),rear_lat_delta_m=dx,linear_delta_m=lin,
       sigma_lat_m=float(np.sqrt(max(0,j@p0@j))))
     for jcol in range(len(kg)):
      row[f'gain_{jcol}']=kg[jcol];row[f'innovation_{jcol}']=rr[jcol];row[f'contribution_{jcol}']=kg[jcol]*rr[jcol]
     allrows.append(row)
  for t,e,tx,et,kind,m in read(D/f'{k}_prod.bin'):
   if kind=='PROD_PRED':
    n6=np.r_[n[:2],np.zeros(4)];P0,P1,F,Q=m['P0'],m['P1'],m['F'],m['Q']
    err=float(np.max(abs(F@P0@F.T+Q-P1)))
    prodrows.append(dict(case=k,t_s=(t-o)*1e-9,kind=kind,var0=float(n6@P0@n6),var1=float(n6@P1@n6),
      matrix_max_error=err,rear_lat_delta_m=float(n6@(m['x1']-m['x0']).ravel())))
    b=n6@F
    for i,ni in enumerate(['x','y','yaw','yaw_bias','vx','wz']):
     for j in range(i,6):
      nj=['x','y','yaw','yaw_bias','vx','wz'][j]
      prodrows[-1]['term_'+ni+'_'+nj]=float(b[i]*P0[i,j]*b[j]*(1 if i==j else 2))
    prodrows[-1]['noise']=float(n6@Q@n6)
   elif kind.startswith('PROD_UPD:'):
    n6=np.r_[n[:2],np.zeros(4)];K=m['K'];r=m['r'].ravel();H=m['H'];P=m['P0']
    prodrows.append(dict(case=k,t_s=(t-o)*1e-9,measurement_t_s=(et-o)*1e-9,kind=kind,delay_slot=m['status'][0,0],
      accepted=m['status'][0,1],var0=float(n6@P@n6),var1=float(n6@m['P1']@n6),
      rear_lat_delta_m=float(n6@(m['x1']-m['x0']).ravel()),linear_delta_m=float(n6@K@r)))
    for i,z in enumerate(n6@K):
     prodrows[-1][f'gain_{i}']=z;prodrows[-1][f'innovation_{i}']=r[i];prodrows[-1][f'contribution_{i}']=z*r[i]
  summ.append(dict(case=k,committed_steps=nstep,eskf_predict_max_matrix_error=maxerr,
                   eskf_gain_max_reconstruction_error=maxupd,minimum_predicted_lat_variance=minp))
 write(D/'ESKF_UPDATES.csv',allrows);write(D/'ESKF_PROPAGATION_BUDGET.csv',parts)
 write(D/'PRODUCTION_EVENTS.csv',prodrows);write(D/'NUMERICAL_CHECKS.csv',summ)
 print(json.dumps(summ,indent=2))
if __name__=='__main__':main()
