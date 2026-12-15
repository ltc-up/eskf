#!/usr/bin/env python3
"""FA6 E1 69-frame diagnostic: N0, robust nearest P2Plane, G0, G1-A/B."""
import csv, hashlib, json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import errors
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose,scale_and_bounds
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField,_compact
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration

BASE=Path('/media/ltc/新加卷/autoeagle/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt')
INDEX=BASE/'capture/capture_index_precise.csv'; GT=BASE.parent/'analysis/gt_pairs.csv'; MAN=BASE/'manifest.json'
OUT=Path('/media/ltc/新加卷/autoeagle/phase_fa6_geometry_validation_2026-12-15/results')

def sha(path):
 h=hashlib.sha256()
 with open(path,'rb') as f:
  for b in iter(lambda:f.read(1<<20),b''): h.update(b)
 return h.hexdigest()
def readrows(path):
 with open(path,newline='') as f:return list(csv.DictReader(f))
def get_pose(row,prefix):
 t=np.array([float(row[f'{prefix}_{k}']) for k in 'xyz'])
 q=np.array([float(row[f'{prefix}_q{k}']) for k in 'xyzw'])
 return t,Rotation.from_quat(q).as_matrix()
def header_windows(manifest,header):
 return [i for i,(a,b) in enumerate(manifest['capture_header_windows_ns']) if int(a)<=int(header)<=int(b)]
def geom_status(field,source,seed_t,seed_R,z):
 L=field_L(source);x,_=_pose(source,seed_t,seed_R,z,L);q=field.query(x,'G1');valid=q.supported;n=int(valid.sum())
 if n==0:return {'status':'NO_GEOMETRIC_CONSTRAINT','supported':0,'supported_fraction':0.,'observable_rank':0,'eigenvalues_scaled':[]}
 # A residual gradient is zero at a good fit and is not an information matrix.
 # Build rows from the winning local plane direction, then map them through
 # the same scaled SE(3) pose Jacobian.
 _,P=_pose(source,seed_t,seed_R,z,L);rows=[]
 if field.tree is not None:
  nbs=field.tree.query_ball_point(x[valid],2.0)
  for xi,js in zip(x[valid],nbs):
   if not js:continue
   js=np.asarray(js,int);d=xi-field.centers[js];b,_=_compact(d,2.0);keep=b>0
   if not np.any(keep):continue
   js=js[keep];b=b[keep];rr=np.einsum('ij,ij->i',d[keep],field.axes[js]);loss=rr*rr
   labels=field.structure[js];scores=[]
   for label in np.unique(labels):
    m=labels==label;den=float(b[m].sum())
    if den>0:scores.append((float(np.dot(b[m],loss[m])/den),int(label),m,den))
   if not scores:continue
   _,_,m,den=min(scores,key=lambda a:(a[0],a[1]));axes=field.axes[js[m]];base=axes[0]
   axes=axes*np.where((axes@base)<0.,-1.,1.)[:,None];normal=np.einsum('i,ij->j',b[m],axes)/den
   norm=np.linalg.norm(normal)
   if norm>1e-12:rows.append(normal/norm)
 rows=np.asarray(rows,float)
 if not len(rows):return {'status':'NO_GEOMETRIC_INFORMATION','supported':n,'supported_fraction':n/len(source),'observable_rank':0,'eigenvalues_scaled':[]}
 ids=np.flatnonzero(valid)[:len(rows)];A=np.einsum('ni,nij->nj',rows,P[ids]);H=A.T@A/max(1,len(A));ev=np.linalg.eigvalsh(.5*(H+H.T));top=max(float(ev[-1]),1e-30);rank=int(np.sum(ev>top*1e-8));pts=x[valid]
 # Rank is descriptive only: a partial set of directions remains reportable.
 return {'status':'PARTIAL_DIRECTIONAL_INFORMATION' if rank<6 else 'MULTIDIRECTIONAL_INFORMATION',
  'supported':n,'supported_fraction':n/len(source),'effective_plane_rows':len(rows),
  'spatial_extent_m':(pts.max(0)-pts.min(0)).tolist(),'observable_rank':rank,
  'eigenvalues_scaled':ev.tolist()}
def field_L(source):return max(1e-6,float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1)))))

class PointPlaneICP:
 def __init__(self,source,target,seed_t,seed_R):
  self.source=np.asarray(source,float);self.target=np.asarray(target,float);self.seed_t=np.asarray(seed_t,float);self.seed_R=np.asarray(seed_R,float)
  self.L,self.bounds=scale_and_bounds(self.source);self.tree=cKDTree(self.target);self.normals,self.reliable=self._normals();self.iterations=0;self.evals=0;self.path=[]
 def _normals(self):
  tree=cKDTree(self.target);k=min(16,len(self.target));_,ids=tree.query(self.target,k=k,workers=1);nb=self.target[ids];mu=nb.mean(1);d=nb-mu[:,None,:];cov=np.einsum('nki,nkj->nij',d,d)/k;ev,U=np.linalg.eigh(cov);ok=(ev[:,1]>1e-10)&(ev[:,0]/np.maximum(ev[:,1],1e-12)<.15)
  return U[:,:,0],ok
 def _fixed(self,z,ids,keep):
  x,J=_pose(self.source,self.seed_t,self.seed_R,z,self.L);d=x-self.target[ids];n=self.normals[ids];r=np.einsum('ij,ij->i',d,n);delta=.20;ab=np.abs(r);rho=np.where(ab<=delta,.5*r*r,delta*(ab-.5*delta));psi=np.where(ab<=delta,r,delta*np.sign(r));psi[~keep]=0.;rho[~keep]=0.;gx=psi[:,None]*n;g=np.einsum('ni,nij->j',gx,J)/len(self.source)
  return float(rho.sum()/len(self.source)),g,r
 def _dynamic_cost(self,z):
  x,_=_pose(self.source,self.seed_t,self.seed_R,z,self.L);dist,ids=self.tree.query(x,k=1,workers=1);keep=self.reliable[ids];d=x-self.target[ids];r=np.einsum('ij,ij->i',d,self.normals[ids]);delta=.20;ab=np.abs(r);rho=np.where(ab<=delta,.5*r*r,delta*(ab-.5*delta));rho[~keep]=0
  return float(rho.mean()),int(keep.sum()),int(np.sum(dist<.75))
 def solve(self,maxiter=60):
  z=np.zeros(6);dyn0,_,_=self._dynamic_cost(z);t0=time.perf_counter();cum=0;reason='outer_budget';accepted=0
  while cum<maxiter and accepted<12:
   x,_=_pose(self.source,self.seed_t,self.seed_R,z,self.L);_,ids=self.tree.query(x,k=1,workers=1);keep=self.reliable[ids]
   if int(keep.sum())<6:reason='insufficient_normals';break
   before,_,_=self._fixed(z,ids,keep);budget=min(10,maxiter-cum)
   def fun(zz):
    self.evals+=1;f,g,_=self._fixed(zz,ids,keep);return f,g
   opt=minimize(fun,z,method='L-BFGS-B',jac=True,bounds=self.bounds.tolist(),options={'maxiter':budget,'maxls':15,'ftol':1e-10,'gtol':1e-5,'maxcor':10})
   cum+=int(opt.nit);proposal=np.asarray(opt.x);after,dyn_n,near_n=self._dynamic_cost(proposal)
   if (not np.isfinite(after) or after>self._dynamic_cost(z)[0]+1e-12
       or (not opt.success and int(opt.nit)==0 and np.array_equal(proposal,z))):
    if np.array_equal(proposal,z) and int(opt.nit)==0:reason='inner_solver_no_step'
    else:reason='dynamic_objective_reject'
    break
   dz=float(np.linalg.norm(proposal[:3]-z[:3]));dr=float(np.linalg.norm(proposal[3:]-z[3:])/self.L);z=proposal;accepted+=1
   self.path.append({'outer':accepted,'inner_nit':int(opt.nit),'inner_success':bool(opt.success),'fixed_cost_before':before,'fixed_cost_after':float(opt.fun),'dynamic_cost':after,'translation_step_m':dz,'rotation_step_rad':dr,'reliable_normals':int(keep.sum()),'dynamic_reliable':dyn_n,'near_0p75m':near_n,'message':str(opt.message)})
   if not np.isfinite(z).all():reason='nonfinite';break
   _,gfinal,_=self._fixed(z,ids,keep)
   if (dz<1e-4 and dr<1e-4 and abs(before-float(opt.fun))<1e-10
       and (opt.success or float(np.linalg.norm(gfinal,np.inf))<1e-5)):
    reason='outer_fixed_point';break
   if cum>=maxiter:reason='iteration_budget';break
  dyn,good,near=self._dynamic_cost(z);x,_=_pose(self.source,self.seed_t,self.seed_R,z,self.L)
  # pose represented relative to same seed with left SE3 increment
  R=Rotation.from_rotvec(z[3:]/self.L).as_matrix()@self.seed_R;t=self.seed_t+z[:3]
  numerical=reason=='outer_fixed_point' and np.isfinite(dyn) and not bool(np.any(np.isclose(z,self.bounds[:,0],atol=1e-5)|np.isclose(z,self.bounds[:,1],atol=1e-5)))
  return {'status':reason,'numerical_convergence':bool(numerical),'iterations':cum,'evaluations':self.evals,'outer_iterations':accepted,'pose_xyz':t.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),'cost':dyn,'supported':good,'supported_fraction':good/len(self.source),'near_0p75m':near,'normal_coverage_fraction':good/len(self.source),'elapsed_ms':(time.perf_counter()-t0)*1000,'path':self.path}

def main():
 OUT.mkdir(parents=True,exist_ok=True);idx=readrows(INDEX);gtrows=readrows(GT);gt={int(r['header_ns']):r for r in gtrows};manifest=json.loads(MAN.read_text());
 rows=[];events=[];by_window={}
 for ir,row in enumerate(idx):
  h=int(row['header_ns']);g=gt.get(h)
  if g is None:raise RuntimeError(f'GT header missing {h}')
  wh=header_windows(manifest,h)
  if len(wh)!=1:raise RuntimeError(f'Header {h} maps to {len(wh)} manifest windows')
  window=int(g['window']);
  if window!=wh[0]:raise RuntimeError(f'GT window {window} disagrees manifest header window {wh}')
  source_path=Path(row['source_file']);map_path=Path(row['map_file']);
  source=pcd.read_pcd_xyz(source_path);target=pcd.read_pcd_xyz(map_path)
  seed_t,seed_R=get_pose(row,'seed');gt_t,gt_R=get_pose(g,'gt')
  if not np.isfinite(source).all() or not np.isfinite(target).all():raise RuntimeError('nonfinite frozen points')
  components,stats=build_components(target);t0=time.perf_counter();a=ContinuousGeometryField(components);fa_ms=(time.perf_counter()-t0)*1000
  t0=time.perf_counter();b=ContinuousGeometryField(components,grouping='consistent');fb_ms=(time.perf_counter()-t0)*1000
  # N0 is the captured native NDT match for this exact Source/ROI/consumed Seed.
  n0_t,n0_R=get_pose(row,'match');n0e=errors(n0_t,n0_R,gt_t,gt_R)
  base={'dataset':'E1','event_id':int(row['event_id']),'frame':int(row['physical_frame_id']),'header_ns':h,'window':window,'speed_mps':float(g['speed_mps']),'curvature_inv_m':float(g['curvature_inv_m']),'source_path':str(source_path),'map_path':str(map_path),'source_sha256':sha(source_path),'map_sha256':sha(map_path),'source_n':len(source),'map_n':len(target),'components_n':len(components),'component_stats':stats,'seed_xyz':seed_t.tolist(),'seed_qxyzw':Rotation.from_matrix(seed_R).as_quat().tolist(),'gt_contract':{'source':'E1 gt_pairs.csv exact header join','gap_ms':float(g['gt_gap_ms'])},'N0':{'status':'captured_native_converged' if row['converged']=='1' else 'captured_native_not_converged','numerical_convergence':row['converged']=='1','pose_xyz':n0_t.tolist(),'pose_qxyzw':Rotation.from_matrix(n0_R).as_quat().tolist(),'gt_error':n0e},'field_build_ms':{'G1A':fa_ms,'G1B':fb_ms}}
  fits={}
  rows.append({'dataset':'E1','event_id':int(row['event_id']),'frame':int(row['physical_frame_id']),'header_ns':h,'window':window,'speed_mps':float(g['speed_mps']),'curvature_inv_m':float(g['curvature_inv_m']),'method':'N0','status':'captured_native_converged' if row['converged']=='1' else 'captured_native_not_converged','numerical_convergence':row['converged']=='1','engineering_qualification':row['converged']=='1','iterations':None,'evaluations':None,'cost':None,'supported':None,'supported_fraction':None,'lateral_m':n0e['lateral_m'],'longitudinal_m':n0e['longitudinal_m'],'xy_m':n0e['xy_m'],'yaw_deg':n0e['yaw_deg'],'elapsed_ms':None})
  for name,field,arm in [('G0',a,'G0'),('G1A',a,'G1'),('G1B',b,'G1')]:
   reg=Registration(field,source,seed_t,seed_R,arm);fit=reg.solve(60);T=np.array(fit['pose_xyz']);R=Rotation.from_quat(fit['pose_qxyzw']).as_matrix();fit['gt_error']=errors(T,R,gt_t,gt_R);fit['numerical_convergence']=bool(fit['converged']);fit['geometry']=geom_status(field,source,seed_t,seed_R,np.asarray(fit['z_scaled_m']));fit['engineering_qualification']=bool(fit['numerical_convergence'] and fit['geometry']['status'] not in ('NO_GEOMETRIC_CONSTRAINT','NO_GEOMETRIC_INFORMATION') and not fit['at_bounds'] and fit['iterations']<60);fit['diagnostic_expansion']=True;fit['candidate_promotion']='NOT_EVALUATED';fits[name]=fit
   er=fit['gt_error'];rows.append({'dataset':'E1','event_id':base['event_id'],'frame':base['frame'],'header_ns':h,'window':window,'speed_mps':base['speed_mps'],'curvature_inv_m':base['curvature_inv_m'],'method':name,'status':fit['status'],'numerical_convergence':fit['numerical_convergence'],'engineering_qualification':fit['engineering_qualification'],'iterations':fit['iterations'],'evaluations':fit['evaluations'],'cost':fit['cost'],'supported':fit['supported'],'supported_fraction':fit['supported']/len(source),'lateral_m':er['lateral_m'],'longitudinal_m':er['longitudinal_m'],'xy_m':er['xy_m'],'yaw_deg':er['yaw_deg'],'elapsed_ms':fit['elapsed_ms']})
  # Independent standard nearest raw point/local PCA normal point-to-plane baseline.
  pp=PointPlaneICP(source,target,seed_t,seed_R).solve(60);pp['gt_error']=errors(np.asarray(pp['pose_xyz']),Rotation.from_quat(pp['pose_qxyzw']).as_matrix(),gt_t,gt_R);pp['geometry_qualification']='PARTIAL_DIRECTIONAL_INFORMATION' if pp['supported'] else 'NO_GEOMETRIC_CONSTRAINT';fits['P0']=pp
  er=pp['gt_error'];rows.append({'dataset':'E1','event_id':base['event_id'],'frame':base['frame'],'header_ns':h,'window':window,'speed_mps':base['speed_mps'],'curvature_inv_m':base['curvature_inv_m'],'method':'P0','status':pp['status'],'numerical_convergence':pp['numerical_convergence'],'engineering_qualification':pp['numerical_convergence'] and pp['supported']>0,'iterations':pp['iterations'],'evaluations':pp['evaluations'],'cost':pp['cost'],'supported':pp['supported'],'supported_fraction':pp['supported_fraction'],'lateral_m':er['lateral_m'],'longitudinal_m':er['longitudinal_m'],'xy_m':er['xy_m'],'yaw_deg':er['yaw_deg'],'elapsed_ms':pp['elapsed_ms']})
  events.append({**base,'fits':fits});by_window.setdefault(str(window),0);by_window[str(window)]+=1
  out={'classification':'MECHANISM_DIAGNOSTIC_EXPANSION','events':events,'windows':by_window,'source_manifest_sha256':sha(INDEX),'gt_sha256':sha(GT),'capture_manifest_sha256':sha(MAN),'runner_sha256':sha(__file__)}
  (OUT/'e1_diagnostic_partial.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
  print(f"{ir+1:02d}/69 win={window} frame={base['frame']} N0={abs(n0e['lateral_m']):.3f} G1A={abs(fits['G1A']['gt_error']['lateral_m']):.3f}/{fits['G1A']['status']} G1B={abs(fits['G1B']['gt_error']['lateral_m']):.3f}/{fits['G1B']['status']} P0={abs(pp['gt_error']['lateral_m']):.3f}/{pp['status']}",flush=True)
  with (OUT/'e1_diagnostic_partial.csv').open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 (OUT/'e1_diagnostic.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
 print('DONE E1 69',len(events))
if __name__=='__main__':main()
