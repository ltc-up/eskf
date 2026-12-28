from pathlib import Path
import mmap,csv,math,sys,json
import numpy as np,yaml
from analyze_full import D,ORIG,WINDOWS,records,index,J,rear,setup_axes,axis_at,Writer
sys.path.insert(0,str(D.parent/'FA70_20261228'))
from analyze import ts,gt,gy,interp
setup_axes()
def nees(p,P,t):
 if t<ts[0] or t>ts[-1]:return {}
 i=np.searchsorted(ts,t).clip(1,len(ts)-1)
 if ts[i]-ts[i-1]>.15:return {}
 g=np.array([np.interp(t,ts,gt[:,j]) for j in range(2)])
 err=p-g
 try:
  L=np.linalg.cholesky(P);v=np.linalg.solve(L,err);n=float(v@v)
 except np.linalg.LinAlgError:n=float('nan')
 return dict(gt_x=g[0],gt_y=g[1],error_x=err[0],error_y=err[1],nees=n,
             inside_95=int(n<=5.991464547))
nf=['case','t_s','x','y','Pxx','Pxy','Pyy','gt_x','gt_y','error_x','error_y','nees','inside_95']
ew=Writer('ESKF_NEES.csv',nf);bw=Writer('PROD_NEES.csv',nf)
pf=['case','receive_t_s','measurement_t_s','kind','delay_slot','nis','lat_innovation','lat_correction','linear_correction','var0','var1','gain_lat_norm']+[f'{key}_{i}' for key in ('r','Rdiag','Sdiag','gain') for i in range(3)]
pw=Writer('PROD_UPDATE_DETAILS.csv',pf)
for k,o in ORIG.items():
 lever=np.array(yaml.safe_load((D/f'{k}.yaml').read_text())['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3])
 if k in ('sim_closed','fault'):
  last=-1
  with open(D/f'{k}_eskf.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
   for et,a,b in index(buf):
    if et-last<100000000:continue
    z=list(records(buf,a,b))[-1];m=z[-1]
    p=rear(m['x1'],m['R1'],lever)[:2];j=J(m['R1'],lever)[:2];P=j@m['P1']@j.T
    t=(et-o)*1e-9;ew.row(case=k,t_s=t,x=p[0],y=p[1],Pxx=P[0,0],Pxy=P[0,1],Pyy=P[1,1],**nees(p,P,t));last=et
 with open(D/f'{k}_prod.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  last_tick=None;latest=None;last_nees=-1
  def flush(t,m):
   global last_nees
   if m is None or k not in ('sim_closed','fault') or t-last_nees<100000000:return
   p=m['x1'].ravel()[:2];P=m['P1'][:2,:2];s=(t-o)*1e-9
   bw.row(case=k,t_s=s,x=p[0],y=p[1],Pxx=P[0,0],Pxy=P[0,1],Pyy=P[1,1],**nees(p,P,s));last_nees=t
  for _,_,t,e,tx,et,kind,m in records(buf):
   if t!=last_tick:
    if last_tick is not None:flush(last_tick,latest)
    last_tick=t
   latest=m
   if not kind.startswith('PROD_UPD:'):continue
   n=axis_at(k,(t-o)*1e-9);n6=np.r_[n[:2],np.zeros(4)]
   r=m['r'].ravel();K=m['K'];S=m['S'];kg=n6@K
   pose=kind=='PROD_UPD:pose'
   d={}
   for i in range(len(r)):
    for key,val in [('r',r),('Rdiag',np.diag(m['R'])),('Sdiag',np.diag(S)),('gain',kg)]:d[f'{key}_{i}']=val[i]
   pw.row(case=k,receive_t_s=(t-o)*1e-9,measurement_t_s=(et-o)*1e-9,kind=kind,
     delay_slot=int(m['status'][0,0]),nis=float(r@np.linalg.solve(S,r)),
     lat_innovation=float(n[:2]@r[:2]) if pose else '',lat_correction=float(n6@(m['x1']-m['x0']).ravel()),
     linear_correction=float(kg@r),var0=float(n6@m['P0']@n6),var1=float(n6@m['P1']@n6),
     gain_lat_norm=float(np.linalg.norm(kg)),**d)
  if last_tick is not None:flush(last_tick,latest)
for w in (ew,bw,pw):w.close()
