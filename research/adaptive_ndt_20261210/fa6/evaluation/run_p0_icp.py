#!/usr/bin/env python3
"""P0: robust nearest-map-point point-to-plane ICP with damped SE(3) GN."""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import errors
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose,scale_and_bounds
BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt')
INDEX=BASE/'capture/capture_index_precise.csv';GT=BASE.parent/'analysis/gt_pairs.csv';OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def pose(r,p):return np.array([float(r[f'{p}_{k}']) for k in 'xyz']),Rotation.from_quat([float(r[f'{p}_q{k}']) for k in 'xyzw']).as_matrix()
class PointPlaneGN:
 def __init__(self,source,target,seed_t,seed_R):
  self.source=np.asarray(source,float);self.target=np.asarray(target,float);self.seed_t=seed_t;self.seed_R=seed_R;self.L,self.bounds=scale_and_bounds(source);self.tree=cKDTree(target);self.normals,self.good=self._normals();self.path=[]
 def _normals(self):
  t=cKDTree(self.target);k=min(16,len(self.target));_,ii=t.query(self.target,k=k,workers=1);a=self.target[ii];mu=a.mean(1);d=a-mu[:,None,:];cov=np.einsum('nki,nkj->nij',d,d)/k;ev,U=np.linalg.eigh(cov);return U[:,:,0],(ev[:,1]>1e-10)&(ev[:,0]/np.maximum(ev[:,1],1e-12)<.15)
 def _evaluate(self,z,need_j=False):
  x,J=_pose(self.source,self.seed_t,self.seed_R,z,self.L);dist,ids=self.tree.query(x,k=1,workers=1);keep=self.good[ids];n=self.normals[ids];r=np.einsum('ij,ij->i',n,x-self.target[ids]);delta=.20;ar=np.abs(r);rho=np.where(ar<=delta,.5*r*r,delta*(ar-.5*delta));psi=np.where(ar<=delta,r,delta*np.sign(r));rho[~keep]=0;psi[~keep]=0;cost=float(rho.mean());info={'valid_normals':int(keep.sum()),'near_075m':int((dist<.75).sum()),'n_points':len(x)}
  if not need_j:return cost,info
  A=np.einsum('ni,nij->nj',n,J);A[~keep]=0
  g=A.T@psi/len(self.source);w=np.ones(len(r));w[ar>delta]=delta/np.maximum(ar[ar>delta],1e-15);w[~keep]=0
  H=(A.T*w)@A/len(self.source)
  return cost,g,H,info
 def solve(self,maxiter=60):
  z=np.zeros(6);cost,info=self._evaluate(z);start=time.perf_counter();damping=1e-3;stop='iteration_budget'
  for it in range(maxiter):
   cost,g,H,info=self._evaluate(z,True)
   D=np.maximum(np.diag(H),1e-8);step=None
   for retry in range(8):
    try:step=np.linalg.solve(H+damping*np.diag(D),-g)
    except np.linalg.LinAlgError:step=np.linalg.lstsq(H+damping*np.diag(D),-g,rcond=1e-12)[0]
    if np.isfinite(step).all():break
    damping*=10
   if step is None or not np.isfinite(step).all():stop='nonfinite_step';break
   accepted=None
   for ls in range(10):
    alpha=.5**ls;trial=z+alpha*step
    if np.any(trial<self.bounds[:,0]) or np.any(trial>self.bounds[:,1]):continue
    trial_cost,trial_info=self._evaluate(trial)
    if np.isfinite(trial_cost) and trial_cost<cost-1e-14:
     accepted=(trial,trial_cost,trial_info,alpha,ls);break
   if accepted is None:
    if np.linalg.norm(g,np.inf)<1e-5:stop='small_gradient';break
    stop='line_search_no_decrease';self.path.append({'iteration':it,'cost':cost,'gradient_inf':float(np.linalg.norm(g,np.inf)),'damping':damping,'trial_count':10,'accepted':False,'valid_normals':info['valid_normals']});break
   old=cost;z,cost,info,alpha,ls=accepted;damping=max(1e-8,damping*.5);step_norm=float(np.linalg.norm(alpha*step));
   self.path.append({'iteration':it+1,'cost_before':old,'cost_after':cost,'actual_decrease':old-cost,'step_m_scaled':step_norm,'alpha':alpha,'line_search_index':ls,'damping_after':damping,'gradient_inf':float(np.linalg.norm(g,np.inf)),'valid_normals':info['valid_normals'],'near_075m':info['near_075m']})
   if step_norm<1e-4 and abs(old-cost)<1e-10:stop='small_step_small_decrease';break
  cost,info=self._evaluate(z);R=Rotation.from_rotvec(z[3:]/self.L).as_matrix()@self.seed_R;t=self.seed_t+z[:3];num=stop in ('small_gradient','small_step_small_decrease') and np.isfinite(cost) and np.isfinite(z).all()
  return {'status':stop,'numerical_convergence':bool(num),'iterations':len(self.path),'pose_xyz':t.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),'cost':cost,'supported':info['valid_normals'],'supported_fraction':info['valid_normals']/len(self.source),'near_075m':info['near_075m'],'elapsed_ms':(time.perf_counter()-start)*1000,'path':self.path}
def main():
 ix=rows(INDEX);gt={int(r['header_ns']):r for r in rows(GT)};out=[];flat=[]
 for i,r in enumerate(ix):
  h=int(r['header_ns']);g=gt[h];src=pcd.read_pcd_xyz(r['source_file']);tgt=pcd.read_pcd_xyz(r['map_file']);st,sR=pose(r,'seed');gp,gR=pose(g,'gt');fit=PointPlaneGN(src,tgt,st,sR).solve();fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gp,gR)
  rec={'frame':int(r['physical_frame_id']),'event_id':int(r['event_id']),'header_ns':h,'window':int(g['window']),'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'source_n':len(src),'target_n':len(tgt),'normal_support_fraction':fit['supported_fraction'],'fit':fit,'N0':{'converged':r['converged']=='1','pose_xyz':[float(r[f'match_{k}']) for k in 'xyz'],'pose_qxyzw':[float(r[f'match_q{k}']) for k in 'xyzw']}}
  out.append(rec);e=fit['gt_error'];flat.append({'frame':rec['frame'],'event_id':rec['event_id'],'header_ns':h,'window':rec['window'],'method':'P0','status':fit['status'],'numerical_convergence':fit['numerical_convergence'],'iterations':fit['iterations'],'cost':fit['cost'],'supported':fit['supported'],'supported_fraction':fit['supported_fraction'],'near_075m':fit['near_075m'],'lateral_m':e['lateral_m'],'longitudinal_m':e['longitudinal_m'],'xy_m':e['xy_m'],'yaw_deg':e['yaw_deg'],'elapsed_ms':fit['elapsed_ms']})
  print(f"{i+1}/69 frame={rec['frame']} {fit['status']} it={fit['iterations']} cost={fit['cost']:.5f} lat={e['lateral_m']:.3f}",flush=True)
  (OUT/'p0_gn_partial.json').write_text(json.dumps({'classification':'MECHANISM_DIAGNOSTIC','events':out,'capture_sha256':sha(INDEX),'gt_sha256':sha(GT),'runner_sha256':sha(__file__)},indent=2,allow_nan=False)+'\n')
  with (OUT/'p0_gn_partial.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
 (OUT/'p0_gn.json').write_text(json.dumps({'classification':'MECHANISM_DIAGNOSTIC','events':out,'capture_sha256':sha(INDEX),'gt_sha256':sha(GT),'runner_sha256':sha(__file__)},indent=2,allow_nan=False)+'\n')
 print('DONE P0',len(out))
if __name__=='__main__':main()
