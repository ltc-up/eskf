import csv, math, json, hashlib, time, struct
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize

EXT=Path('/tmp/udf_tmp')
E1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10')
EXT.mkdir(parents=True,exist_ok=True)
INDEX=E1/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
GT=E1/'analysis/gt_pairs.csv'; C0=E1/'analysis/c_only_align.csv'
SPACING=0.5; MARGIN_XY=14.0; MARGIN_Z=5.0; DMAX=4.0; HUBER=1.0
FRAME_IDS=['60','470','838','929','1165','1431','1907']

def readcsv(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read_pcd_xyz(path):
 b=Path(path).read_bytes();o=b.index(b'DATA binary\n')+len(b'DATA binary\n'); h=b[:o].decode('ascii')
 fields=next(x.split()[1:] for x in h.splitlines() if x.startswith('FIELDS ')); sizes=list(map(int,next(x.split()[1:] for x in h.splitlines() if x.startswith('SIZE ')))); types=next(x.split()[1:] for x in h.splitlines() if x.startswith('TYPE ')); counts=list(map(int,next(x.split()[1:] for x in h.splitlines() if x.startswith('COUNT '))))
 dt=[]
 for f,s,t,c in zip(fields,sizes,types,counts):
  code={('F',4):'f4',('F',8):'f8',('U',1):'u1',('U',2):'u2',('U',4):'u4',('I',1):'i1',('I',2):'i2',('I',4):'i4'}[(t,s)];dt.append((f,code,(c,)) if c>1 else (f,code))
 arr=np.frombuffer(b[o:],dtype=np.dtype(dt)); xyz=np.column_stack([arr['x'],arr['y'],arr['z']]).astype(np.float64);return xyz
class UDF:
 def __init__(self,points,lo,hi,h):
  self.h=h;self.lo=lo;self.dmax=DMAX;self.shape=np.ceil((hi-lo)/h).astype(int)+1; self.hi=lo+(self.shape-1)*h
  self.grid=np.empty(tuple(self.shape),np.float32); tree=cKDTree(points)
  n=int(np.prod(self.shape)); flat=np.arange(n,dtype=np.int64); ny,nz=int(self.shape[1]),int(self.shape[2]); chunk=250000
  for b in range(0,n,chunk):
   ix=flat[b:b+chunk]//(ny*nz); iy=(flat[b:b+chunk]//nz)%ny; iz=flat[b:b+chunk]%nz
   q=self.lo+np.column_stack((ix,iy,iz))*h
   d=tree.query(q,k=1,workers=1)[0];self.grid[ix,iy,iz]=np.minimum(d,DMAX)
 def query(self,p):
  u=(p-self.lo)/self.h;i=np.floor(u).astype(np.int64);f=u-i
  valid=np.all((i>=0)&(i+1<self.shape),axis=1);d=np.full(len(p),self.dmax);g=np.zeros_like(p)
  if not np.any(valid):return d,g
  iv=i[valid];fv=f[valid];dv=np.zeros(len(iv));gv=np.zeros((len(iv),3))
  # trilinear basis and exact derivative within each cell
  for a in (0,1):
   for b in (0,1):
    for c in (0,1):
     wx=fv[:,0] if a else 1-fv[:,0];wy=fv[:,1] if b else 1-fv[:,1];wz=fv[:,2] if c else 1-fv[:,2]
     val=self.grid[iv[:,0]+a,iv[:,1]+b,iv[:,2]+c]
     dv+=wx*wy*wz*val
     gv[:,0]+=(1 if a else -1)*wy*wz*val/self.h
     gv[:,1]+=(1 if b else -1)*wx*wz*val/self.h
     gv[:,2]+=(1 if c else -1)*wx*wy*val/self.h
  d[valid]=dv;g[valid]=gv;return d,g

def skew(v):return np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0.]])
def so3_left_jac(w):
 th=np.linalg.norm(w);W=skew(w)
 if th<1e-7:return np.eye(3)+.5*W+(1/6)*W@W
 return np.eye(3)+(1-math.cos(th))/th**2*W+(th-math.sin(th))/th**3*(W@W)
def run_synthetic():
 h=.5;lo=np.array([-2.,-2.,-2.]);hi=np.array([2.,2.,2.]);axes=[lo[i]+np.arange(9)*h for i in range(3)];X,Y,Z=np.meshgrid(*axes,indexing='ij')
 tests={}
 for nm,g in [('plane',np.abs(X)),('corner',np.minimum(np.abs(X),np.abs(Y)))]:
  field=UDF.__new__(UDF);field.h=h;field.lo=lo;field.shape=np.array(g.shape);field.dmax=DMAX;field.grid=g.astype(np.float32)
  rng=np.random.default_rng(302);q=rng.uniform(-1.7,1.7,(1000,3));
  if nm=='plane':q[:,0]=rng.choice([-1,1],1000)*rng.uniform(.1,1.7,1000)
  else:
   q[:,0]=rng.uniform(.15,1.7,1000);q[:,1]=rng.uniform(.15,1.7,1000);flip=rng.integers(0,2,1000).astype(bool);q[flip,0]*=-1;q[~flip,1]*=-1;q=q[np.abs(np.abs(q[:,0])-np.abs(q[:,1]))>.8]
  d,grad=field.query(q);fd=np.zeros_like(grad);eps=1e-4
  for k in range(3):
   e=np.zeros(3);e[k]=eps;fd[:,k]=(field.query(q+e)[0]-field.query(q-e)[0])/(2*eps)
  if nm=='plane':truth=np.abs(q[:,0]);tg=np.column_stack((np.sign(q[:,0]),np.zeros(len(q)),np.zeros(len(q))))
  else:
   choosex=np.abs(q[:,0])<np.abs(q[:,1]);truth=np.minimum(np.abs(q[:,0]),np.abs(q[:,1]));tg=np.zeros_like(q);tg[choosex,0]=np.sign(q[choosex,0]);tg[~choosex,1]=np.sign(q[~choosex,1])
  tests[nm]={'value_max_abs_error_m':float(np.max(np.abs(d-truth))),'analytic_gradient_max_abs_error':float(np.max(np.abs(grad-tg))),'finite_difference_gradient_max_abs_error':float(np.max(np.abs(grad-fd))),'queries':len(q),'zero_at_plane':float(field.query(np.column_stack((np.zeros(10),np.linspace(-1,1,10),np.zeros(10))))[0].max())}
 return tests

def main():
 syn=run_synthetic();print('SYN',json.dumps(syn))
 with open(INDEX,newline='') as f:idx=list(csv.DictReader(f))
 gt={r['frame']:r for r in readcsv(GT)};c0={r['frame']:r for r in readcsv(C0) if r['arm']=='C0' and r['repeat']=='0'}
 results=[]
 for fid in FRAME_IDS:
  r=next(x for x in idx if x['physical_frame_id']==fid);g=gt[fid];b=c0[fid]
  t0=time.perf_counter();src=read_pcd_xyz(r['source_file']);target=read_pcd_xyz(r['map_file']);load_ms=(time.perf_counter()-t0)*1000
  q0=np.array([float(r['seed_qx']),float(r['seed_qy']),float(r['seed_qz']),float(r['seed_qw'])]);R0=Rotation.from_quat(q0).as_matrix();p0=np.array([float(r[f'seed_{k}']) for k in 'xyz'])
  y0=src@R0.T+p0;lo=y0.min(0)-np.array([MARGIN_XY,MARGIN_XY,MARGIN_Z]);hi=y0.max(0)+np.array([MARGIN_XY,MARGIN_XY,MARGIN_Z]);lo=np.floor(lo/SPACING)*SPACING;hi=np.ceil(hi/SPACING)*SPACING
  tb=time.perf_counter();field=UDF(target,lo,hi,SPACING);build_ms=(time.perf_counter()-tb)*1000
  query_ms=[0.];evals=[0]; support=[0.]
  def objective(x):
   dR=Rotation.from_rotvec(x[3:]);R=dR.as_matrix()@R0;t=p0+x[:3];y=src@R.T+t
   tq=time.perf_counter();d,gd=field.query(y);query_ms[0]+=(time.perf_counter()-tq)*1000;evals[0]+=1
   active=d<HUBER;support[0]=float(np.mean(active));rho=np.where(active,.5*d*d,HUBER*(d-.5*HUBER));der=np.where(active,d,HUBER)*gd
   grad_t=der.mean(0);local=(src@R0.T)@dR.as_matrix().T
   grad_w=np.cross(local,der).mean(0);grad_rot=so3_left_jac(x[3:]).T@grad_w
   return float(rho.mean()),np.r_[grad_t,grad_rot]
  bounds=[(-1.5,1.5)]*3+[(-.08,.08)]*3
  t_align=time.perf_counter();opt=minimize(objective,np.zeros(6),method='L-BFGS-B',jac=True,bounds=bounds,options={'maxiter':60,'ftol':1e-9,'gtol':1e-5,'maxls':20,'maxcor':10});align_ms=(time.perf_counter()-t_align)*1000
  dfinal=Rotation.from_rotvec(opt.x[3:]);Rf=dfinal.as_matrix()@R0;pf=p0+opt.x[:3];qf=Rotation.from_matrix(Rf).as_quat();
  # share 09 metric contract
  def err(pos,quat):
   delta=pos-np.array([float(g['gt_'+k]) for k in 'xyz']);qg=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);f=qg.apply([1,0,0]);f[2]=0;f/=np.linalg.norm(f);left=np.array([-f[1],f[0],0]);q=Rotation.from_quat(quat);return {'xy_m':float(np.linalg.norm(delta[:2])),'lateral_m':float(delta@left),'longitudinal_m':float(delta@f),'yaw_deg':float((q*qg.inv()).as_euler('xyz',degrees=True)[2])}
  e=err(pf,qf);ne=err(np.array([float(b['final_'+k]) for k in 'xyz']),[float(b['final_q'+k]) for k in 'xyzw']);se=err(p0,q0)
  # seed/final average objective / support values separate from optimize history
  endcost,grad=objective(opt.x)
  row={'frame':fid,'header_ns':r['header_ns'],'window':int(g['window']),'map_hash':r['map_hash_fnv64'],'source_points':len(src),'target_points':len(target),'grid_spacing_m':SPACING,'grid_dims':field.shape.tolist(),'grid_samples':int(np.prod(field.shape)),'field_domain_m':(field.hi-field.lo).tolist(),'grid_field_storage_bytes':int(field.grid.nbytes),'pcd_load_ms':load_ms,'map_field_precompute_ms':build_ms,'align_ms':align_ms,'query_ms_total_including_align':query_ms[0],'query_eval_count':evals[0],'source_query_count':len(src)*evals[0],'final_cost_mean_huber_m2':endcost,'optimizer_success':bool(opt.success),'optimizer_status':int(opt.status),'optimizer_message':str(opt.message),'optimizer_iterations':int(opt.nit),'support_fraction_d_lt_1m_at_final':float(np.mean(field.query(src@Rf.T+pf)[0]<HUBER)),'pose_delta_translation_from_seed_m':opt.x[:3].tolist(),'pose_delta_rotation_from_seed_deg':np.degrees(opt.x[3:]).tolist(),'seed_error':se,'ndt_c0_error':ne,'udf_error':e,'delta_abs_lateral_vs_ndt_m':abs(ne['lateral_m'])-abs(e['lateral_m']),'delta_xy_vs_ndt_m':ne['xy_m']-e['xy_m'],'seed_xyz':p0.tolist(),'udf_xyz':pf.tolist(),'ndt_xyz':[float(b['final_'+k]) for k in 'xyz']}
  results.append(row);print('FRAME',fid,json.dumps({k:row[k] for k in ['window','source_points','target_points','grid_dims','map_field_precompute_ms','align_ms','query_ms_total_including_align','optimizer_success','optimizer_iterations','delta_abs_lateral_vs_ndt_m','delta_xy_vs_ndt_m']}),flush=True)
  del src,target,field
 out={'candidate':'rigid trilinear UDF to nearest frozen ROI point; no sign/ray carving','qualification':'Point-set field only, target ROI is frozen 0.8m-preprocessed map PCD; not TSDF or unbiased continuous surface distance','constants':{'grid_spacing_m':SPACING,'margin_xy_m':MARGIN_XY,'margin_z_m':MARGIN_Z,'distance_truncation_m':DMAX,'huber_delta_m':HUBER,'translation_bounds_m':1.5,'rotation_component_bounds_rad':.08,'optimizer':'L-BFGS-B maxiter=60, no GT/prior term'},'synthetic_checks':syn,'frames':results,'input_hashes':{'capture_index':sha(INDEX),'gt_pairs':sha(GT),'c0':sha(C0)},'runner_sha256':sha(__file__),'limitations':['seven selected frames only; not all 69','source and target are frozen 0.8m inputs; no native raw point-map comparison','no ray/free-space information, therefore no signed distance or visibility reasoning','TDF candidate is tested only as rigid front-end, not fusion']}
 (EXT/'udf_experiment_results.json').write_text(json.dumps(out,indent=2));
 with open(EXT/'udf_experiment_results.csv','w',newline='') as f:
  keys=list(results[0]);w=csv.DictWriter(f,fieldnames=keys);w.writeheader()
  for r in results:w.writerow({k:(json.dumps(v) if isinstance(v,(list,dict)) else v) for k,v in r.items()})
 print('DONE',EXT)
if __name__=='__main__':main()
