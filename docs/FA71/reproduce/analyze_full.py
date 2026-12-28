from pathlib import Path
import mmap,struct,csv,collections,json,math
import numpy as np,yaml
from analyze_trace import ORIG,J,skew,rear
D=Path(__file__).resolve().parent
WINDOWS=dict(sim_closed=[(76,98),(122.3,129),(192.6,199.5),(228.4,235),(335.5,342),(377.7,385)],
 fault=[(76,98),(122.3,129),(192.6,199.5),(228.4,235),(335.5,342),(377.7,385)],
 l44=[(66,78),(150,190),(290,294),(337,341),(905,918)],l7=[(952.627,971.804),(1001,1178)])
def records(buf,start=0,end=None,decode=True):
 pos=start;end=len(buf) if end is None else end
 def string(p):
  n=struct.unpack_from('<I',buf,p)[0];return buf[p+4:p+4+n].decode(),p+4+n
 while pos<end:
  begin=pos;t,e,tx,et=struct.unpack_from('<qQQq',buf,pos);pos+=32
  kind,pos=string(pos);n=struct.unpack_from('<I',buf,pos)[0];pos+=4;m={}
  for _ in range(n):
   key,pos=string(pos);r,c=struct.unpack_from('<ii',buf,pos);pos+=8
   size=r*c*8
   if decode:m[key]=np.frombuffer(buf,dtype='<f8',count=r*c,offset=pos).reshape(r,c).copy()
   pos+=size
  yield begin,pos,t,e,tx,et,kind,m
def index(buf):
 committed={};pending={};last=None;begin=0
 for a,b,t,e,tx,et,kind,_ in records(buf,decode=False):
  if kind.startswith('TX_'):
   if kind=='TX_COMMIT':committed.update(pending)
   pending={};last=None
  elif e:
   if (e,tx)!=last:begin=a;last=(e,tx)
   if kind.startswith('ESKF_STEP:'):pending[e]=(et,begin,b)
 return sorted(committed.values(),key=lambda x:(x[0],x[1]))
class Writer:
 def __init__(self,name,fields):
  self.f=open(D/name,'w',newline='');self.w=csv.DictWriter(self.f,fieldnames=fields,extrasaction='raise');self.w.writeheader()
 def row(self,**kw):self.w.writerow(kw)
 def close(self):self.f.close()
def axis_at(k,t):
 from scipy.spatial.transform import Rotation
 a=AXES[k]
 for lo,hi,n in a:
  if lo-1<=t<=hi+1:return n
 return a[0][2]
AXES={}
def setup_axes():
 from scipy.spatial.transform import Rotation
 for k,o in ORIG.items():
  a=np.load(D.parent/'FA69_20261228'/f'{k}_A0.npz');h=a['h'];x=a['x'];out=[]
  for lo,hi in WINDOWS[k]:
   i=min(np.searchsorted(h,o+int(lo*1e9)),len(h)-1)
   yaw=Rotation.from_quat(x[i,3:7]).as_euler('ZYX')[0]
   out.append((lo,hi,np.array([-math.sin(yaw),math.cos(yaw),0.])))
  AXES[k]=out
def rpy(R):
 return [math.atan2(R[2,1],R[2,2]),math.asin(np.clip(-R[2,0],-1,1)),math.atan2(R[1,0],R[0,0])]
groups=['p','v','theta','bg','ba'];qgroups=['gyro','accel','bg_rw','ba_rw']
terms=[a+'_'+b for i,a in enumerate(groups) for b in groups[i:]]
base=['case','event_id','tx','t_s','source']
propfields=base+['var0','var1','delta_var','reconstruction_error','matrix_max_error','rear_lat_delta_m']+terms+['Q_'+x for x in qgroups]
updfields=base+['accepted','final_step_match','nis','var0','var1','rear_lat_delta_m','linear_delta_m']+[f'{key}_{i}' for key in ('gain','innovation','contribution','Rdiag','Sdiag') for i in range(6)]
statefields=['case','event_id','tx','t_s','reason','event_type','accepted','rear_x','rear_y','rear_z','v_imu_x','v_imu_y','v_imu_z','roll','pitch','yaw','bg_x','bg_y','bg_z','ba_x','ba_y','ba_z','lat_var','lon_var','lat_vel_var','lat_pv']+[f'lat_p_{g}_{i}' for g in ('theta','ba') for i in range(3)]
prodfields=['case','t_s','measurement_t_s','kind','delay_slot','accepted','var0','var1','matrix_max_error','rear_lat_delta_m','linear_delta_m','noise']+[f'term_{a}_{b}' for i,a in enumerate(['x','y','yaw','yaw_bias','vx','wz']) for b in ['x','y','yaw','yaw_bias','vx','wz'][i:]]+[f'{key}_{i}' for key in ('gain','innovation','contribution') for i in range(3)]
def main():
 setup_axes()
 pw=Writer('ESKF_PROPAGATION_BUDGET.csv',propfields);uw=Writer('ESKF_UPDATES.csv',updfields)
 sw=Writer('ESKF_STATES.csv',statefields);bw=Writer('PRODUCTION_EVENTS.csv',prodfields)
 summaries=[]
 for k,o in ORIG.items():
  cfg=yaml.safe_load((D/f'{k}.yaml').read_text())['/**']['ros__parameters'];lever=np.array(cfg['extrinsics']['imu_bosch'][:3])
  maxp=maxk=maxb=0.;ns=nu=npred=0
  with open(D/f'{k}_eskf.bin','rb') as f, mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
   idx=index(buf)
   for et,a,b in idx:
    rs=list(records(buf,a,b));step=rs[-1];_,_,t,e,tx,et,kind,m=step
    if not kind.startswith('ESKF_STEP:'):continue
    ns+=1;ts=(et-o)*1e-9;n=axis_at(k,ts);J1=n@J(m['R1'],lever);P=m['P1'];x=m['x1'];p=rear(x,m['R1'],lever)
    yaw=rpy(m['R1']);u=np.array([math.cos(yaw[2]),math.sin(yaw[2]),0.]);jl=u@J(m['R1'],lever)
    jv=np.r_[np.zeros(3),n,np.zeros(9)]
    sw.row(case=k,event_id=e,tx=tx,t_s=ts,reason=kind.split(':',1)[1],event_type=int(m['status'][0,0]),
      accepted=int(m['status'][0,1]),rear_x=p[0],rear_y=p[1],rear_z=p[2],v_imu_x=x[1,0],v_imu_y=x[1,1],v_imu_z=x[1,2],
      roll=yaw[0],pitch=yaw[1],yaw=yaw[2],bg_x=x[2,0],bg_y=x[2,1],bg_z=x[2,2],ba_x=x[3,0],ba_y=x[3,1],ba_z=x[3,2],
      lat_var=J1@P@J1,lon_var=jl@P@jl,lat_vel_var=jv@P@jv,lat_pv=J1@P@jv,
      **{f'lat_p_{g}_{i}':float((J1@P)[offset+i]) for g,offset in [('theta',6),('ba',12)] for i in range(3)})
    for _,_,t,e,tx,et,kind,v in rs[:-1]:
     common=dict(case=k,event_id=e,tx=tx,t_s=ts)
     if kind=='ESKF_PRED':
      p0,p1,F,G,Q=(v[s] for s in ('P0','P1','F','G','Q'));j0=n@J(v['R0'],lever);j1=n@J(v['R1'],lever)
      pred=F@p0@F.T+G@Q@G.T;err=float(np.max(abs(pred-p1)));maxp=max(maxp,err)
      b1=j1@F;bq=j1@G;d={}
      for i,ni in enumerate(groups):
       ii=slice(3*i,3*i+3)
       for j in range(i,5):
        jj=slice(3*j,3*j+3);d[ni+'_'+groups[j]]=float(b1[ii]@p0[ii,jj]@b1[jj]*(1 if i==j else 2))
      for i,ni in enumerate(qgroups):
       ii=slice(3*i,3*i+3);d['Q_'+ni]=float(bq[ii]@Q[ii,ii]@bq[ii])
      var0=float(j0@p0@j0);var1=float(j1@p1@j1);npred+=1
      pw.row(**common,source='IMU',var0=var0,var1=var1,delta_var=var1-var0,
        reconstruction_error=sum(d.values())-var1,matrix_max_error=err,
        rear_lat_delta_m=float(n@(rear(v['x1'],v['R1'],lever)-rear(v['x0'],v['R0'],lever))),**d)
     elif kind.startswith('ESKF_UPD:'):
      source=kind.split(':',1)[1];p0,p1=v['P0'],v['P1'];H,R,r,S,K=(v[s] for s in ('H','R','r','S','K'))
      accepted=bool(v['status'][0,0]);j=n@J(v['R0'],lever);j1=n@J(v['R1'],lever)
      match=accepted and np.allclose(p1,m['P1'],rtol=1e-11,atol=1e-13) and np.allclose(v['x1'],m['x1'],rtol=0,atol=1e-12)
      kg=j@K if K.size else np.empty(0);rr=r.ravel()
      if S.size and K.size:
       try:maxk=max(maxk,float(np.max(abs(K-np.linalg.solve(S,H@p0).T))))
       except np.linalg.LinAlgError:pass
      d={}
      for i in range(6):
       for key,val in [('gain',kg),('innovation',rr),('contribution',kg*rr if kg.size else []),
                       ('Rdiag',np.diag(R)),('Sdiag',np.diag(S))]:
        if i<len(val):d[f'{key}_{i}']=float(val[i])
      uw.row(**common,source=source,accepted=int(accepted),final_step_match=int(match),nis=v['status'][0,1],
       var0=float(j@p0@j),var1=float(j1@p1@j1),
       rear_lat_delta_m=float(n@(rear(v['x1'],v['R1'],lever)-rear(v['x0'],v['R0'],lever))),
       linear_delta_m=float(kg@rr) if kg.size else '',**d);nu+=1
  with open(D/f'{k}_prod.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
   for _,_,t,e,tx,et,kind,m in records(buf):
    ts=(t-o)*1e-9;n=axis_at(k,ts);n6=np.r_[n[:2],np.zeros(4)]
    if kind=='PROD_PRED':
     P0,P1,F,Q=(m[s] for s in ('P0','P1','F','Q'))
     err=float(np.max(abs(F@P0@F.T+Q-P1)));maxb=max(maxb,err);bb=n6@F;d={}
     names=['x','y','yaw','yaw_bias','vx','wz']
     for i,ni in enumerate(names):
      for j in range(i,6):d['term_'+ni+'_'+names[j]]=float(bb[i]*P0[i,j]*bb[j]*(1 if i==j else 2))
     bw.row(case=k,t_s=ts,kind=kind,var0=n6@P0@n6,var1=n6@P1@n6,matrix_max_error=err,
       rear_lat_delta_m=float(n6@(m['x1']-m['x0']).ravel()),noise=float(n6@Q@n6),**d)
    elif kind.startswith('PROD_UPD:'):
     K=m['K'];rr=m['r'].ravel();P=m['P0'];P1=m['P1'];kg=n6@K;d={}
     err=float(np.max(abs(P-K@m['H']@m['Pch'].T-P1)))
     for i in range(len(kg)):
      d.update({f'gain_{i}':kg[i],f'innovation_{i}':rr[i],f'contribution_{i}':kg[i]*rr[i]})
     bw.row(case=k,t_s=ts,measurement_t_s=(et-o)*1e-9,kind=kind,delay_slot=m['status'][0,0],
       accepted=m['status'][0,1],var0=n6@P@n6,var1=n6@P1@n6,matrix_max_error=err,
       rear_lat_delta_m=float(n6@(m['x1']-m['x0']).ravel()),linear_delta_m=float(kg@rr),**d)
  summaries.append(dict(case=k,final_steps=ns,propagations=npred,update_invocations=nu,
                        eskf_max_predict_error=maxp,eskf_max_gain_error=maxk,prod_max_predict_error=maxb))
 for w in [pw,uw,sw,bw]:w.close()
 (D/'NUMERICAL_CHECKS.json').write_text(json.dumps(summaries,indent=2));print(json.dumps(summaries,indent=2))
if __name__=='__main__':main()
