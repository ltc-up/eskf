#!/usr/bin/env python3
"""Small preregistered seed-basin diagnostic for NDT/UDF/G1B at 3 bends + straight."""
import csv, hashlib, json, subprocess, time, sys
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose,scale_and_bounds
from research.adaptive_ndt_20261210.fa7.evaluation.same_pose_objective_analysis import UDFField,sha,metric_errors
BASE=Path('/media/ltc/新加卷/autoeagle'); ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt'; CAP=E1/'capture/capture_index_precise.csv';GT=E1.parent/'analysis/gt_pairs.csv'
UDFJ=json.load(open(BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json')); UDFMETA={x['map_sha256']:x for x in UDFJ['fields']}
NATIVE=ARCH/'build/native_ndt_probe_fa7'
OFFSETS=[('none',0.),('lat_m',-.50),('lat_m',-.25),('lat_m',.25),('lat_m',.50),('yaw_deg',-1.),('yaw_deg',-.5),('yaw_deg',.5),('yaw_deg',1.)]

def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rr):
 if not rr:return
 fields=list(dict.fromkeys(k for x in rr for k in x))
 with open(p,'w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rr)
def build_udf_field(meta_path,target,source,seed):
 from historical_audit.udf_field_impl_snapshot import SPACING,DMAX,MARGIN_XY,MARGIN_Z
 center=source@seed[1].as_matrix().T+seed[0];lo=np.floor((center.min(0)-np.array([MARGIN_XY,MARGIN_XY,MARGIN_Z]))/SPACING)*SPACING;hi=np.ceil((center.max(0)+np.array([MARGIN_XY,MARGIN_XY,MARGIN_Z]))/SPACING)*SPACING;shape=np.ceil((hi-lo)/SPACING).astype(int)+1
 import time
 tic=time.perf_counter();grid=np.empty(tuple(shape),np.float32);tree=cKDTree(target);n=int(np.prod(shape));ny,nz=int(shape[1]),int(shape[2]);chunk=250000
 for b in range(0,n,chunk):
  flat=np.arange(b,min(n,b+chunk),dtype=np.int64);ix=flat//(ny*nz);iy=(flat//nz)%ny;iz=flat%nz;q=lo+np.column_stack((ix,iy,iz))*SPACING;grid[ix,iy,iz]=np.minimum(tree.query(q,k=1,workers=1)[0],DMAX)
 meta_path.parent.mkdir(parents=True,exist_ok=True);grid_path=meta_path.with_suffix('.npy');np.save(grid_path,grid);import hashlib
 meta={'grid_file':str(grid_path),'grid_sha256':hashlib.sha256(grid_path.read_bytes()).hexdigest(),'lo':lo.tolist(),'shape':shape.tolist(),'spacing':SPACING,'dmax':DMAX,'build_ms':(time.perf_counter()-tic)*1000,'definition':'unsigned Euclidean distance to frozen ROI .8m PCD points, float32 grid vertices, trilinear, 4m truncation; FA1 original construction'};meta_path.write_text(json.dumps(meta,indent=2)+'\n');return UDFField(meta),meta
def optimize(method,source,tgt,seed,gt,field=None,udf=None,maxiter=60):
 L,bounds=scale_and_bounds(source)
 def fg(z):
  x,P=_pose(source,seed[0],seed[1].as_matrix(),z,L)
  if method=='G1B':q=field.query(x,arm='G1');cost=q.cost;gm=q.gradient
  else:
   d,gd,valid,_=udf.distance(x);psi=np.minimum(d,1.);cost=np.where(d<=1.,.5*d*d,d-.5);gm=(psi[:,None]*gd);gm[~valid]=0.
  return float(np.mean(cost)),np.einsum('ni,nij->j',gm,P)/len(source)
 tic=time.perf_counter();ans=minimize(fg,np.zeros(6),method='L-BFGS-B',jac=True,bounds=bounds.tolist(),options={'maxiter':maxiter,'maxls':20,'ftol':1e-10,'gtol':1e-5,'maxcor':12});elapsed=(time.perf_counter()-tic)*1000
 z=np.asarray(ans.x);w=z[3:]/L;R=Rotation.from_rotvec(w)*seed[1];p=seed[0]+z[:3]
 err=metric_errors(p,R,gt[0],gt[1]);at=bool(np.any(np.isclose(z,bounds[:,0],atol=1e-5)|np.isclose(z,bounds[:,1],atol=1e-5)))
 return {'pose_xyz':p.tolist(),'pose_qxyzw':R.as_quat().tolist(),'cost':float(ans.fun),'iterations':int(ans.nit),'evaluations':int(ans.nfev),'optimizer_success':bool(ans.success),'status':str(ans.message),'at_bounds':at,'elapsed_ms':elapsed,'gt_error':err}
def main():
 cap=rows(CAP);gtrows=rows(GT);gt_by={int(x['header_ns']):x for x in gtrows}
 # Pick max-curvature frame in each preselected manifest window; windows 4 and 6 are the same bend, so use 1,3,5 plus straight window 2.
 picks=[]
 for win in (1,2,3,5):
  rr=[x for x in gtrows if int(x['window'])==win]
  if win==2: g=max(rr,key=lambda x:float(x['speed_mps']))
  else:g=max(rr,key=lambda x:abs(float(x['curvature_inv_m']))*max(float(x['speed_mps']),1.))
  h=int(g['header_ns']);c=next(x for x in cap if int(x['header_ns'])==h)
  picks.append((win,c,g))
 out=[]
 for wi,(win,c,g) in enumerate(picks):
  frame=int(c['physical_frame_id']);src=pcd.read_pcd_xyz(c['source_file']);target=pcd.read_pcd_xyz(c['map_file']);t=np.array([float(c['seed_'+k]) for k in 'xyz']);R=Rotation.from_quat([float(c['seed_q'+k]) for k in 'xyzw']);gp=np.array([float(g['gt_'+k]) for k in 'xyz']);gR=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);gt=(gp,gR)
  lat=gR.apply([0.,1.,0.]);components,stats=build_components(target);field=ContinuousGeometryField(components,grouping='consistent');um=UDFMETA.get(hashlib.sha256(Path(c['map_file']).read_bytes()).hexdigest())
  if um is None:udf,um=build_udf_field(ARCH/'seed_perturbation'/f'udf_frame_{frame}.json',target,src,(t,R))
  else:udf=UDFField(um)
  print('scene',win,'frame',frame,'source',len(src),flush=True)
  for typ,val in OFFSETS:
   if typ=='none':p2=t;R2=R
   elif typ=='lat_m':p2=t+val*lat;R2=R
   else:p2=t;R2=Rotation.from_euler('z',np.deg2rad(val))*R
   pert=(p2,R2);pert_err=metric_errors(p2,R2,gp,gR)
   for method in ('NDT','UDF','G1B'):
    if method=='NDT':
     tmp=ARCH/'seed_perturbation';tmp.mkdir(parents=True,exist_ok=True);path=tmp/f'ndt_{frame}_{typ}_{str(val).replace("-","m").replace(".","p")}.json'
     cmd=[str(NATIVE),c['map_file'],c['source_file'],str(path),*(str(float(x)) for x in p2),*(str(float(x)) for x in R2.as_quat()),str(frame),'summary']
     run=subprocess.run(cmd,text=True,capture_output=True,check=True);nd=json.load(open(path));fit={'pose_xyz':nd['native_pose']['xyz'],'pose_qxyzw':nd['native_pose']['qxyzw'],'iterations':nd['iterations'],'fitness':nd['fitness'],'score':nd['score'],'native_converged':nd['converged'],'elapsed_ms':None,'gt_error':metric_errors(np.array(nd['native_pose']['xyz']),Rotation.from_quat(nd['native_pose']['qxyzw']),gp,gR)}
    else:fit=optimize(method,src,target,pert,gt,field=field,udf=udf)
    end=(np.array(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']))
    out.append({'window':win,'physical_frame_id':frame,'header_ns':int(c['header_ns']),'source_sha256':hashlib.sha256(Path(c['source_file']).read_bytes()).hexdigest(),'map_sha256':hashlib.sha256(Path(c['map_file']).read_bytes()).hexdigest(),'seed_header_ns':int(c['seed_header_ns']),
      'method':method,'perturbation_type':typ,'perturbation_value':val,'perturbed_seed_lat_error_m':pert_err['lat_m'],'perturbed_seed_xy_error_m':pert_err['xy_m'],'perturbed_seed_yaw_error_deg':pert_err['yaw_deg'],
      'final_lat_error_m':fit['gt_error']['lat_m'],'final_long_error_m':fit['gt_error']['long_m'],'final_xy_error_m':fit['gt_error']['xy_m'],'final_yaw_error_deg':fit['gt_error']['yaw_deg'],
      'final_from_unperturbed_seed_xyz_m':float(np.linalg.norm(end[0]-t)),'iterations':fit.get('iterations'),'native_converged':fit.get('native_converged'),'optimizer_success':fit.get('optimizer_success'),'at_bounds':fit.get('at_bounds'),'elapsed_ms':fit.get('elapsed_ms'),'status':fit.get('status'),'fitness':fit.get('fitness'),'objective':fit.get('cost'),'udf_grid_sha256':um.get('grid_sha256'),'udf_grid_build_ms':um.get('build_ms'),'scope':'diagnostic seed-basin test; NDT native PCL-OMP, UDF/G1B shared L-BFGS-B scaled coordinates; E1 historical development data'})
   print('  ',typ,val,'finished',flush=True)
  writecsv(ARCH/'seed_perturbation/seed_perturbation.csv',out)
  (ARCH/'seed_perturbation/seed_perturbation.json').write_text(json.dumps({'selected_windows':[{'window':w,'frame':int(c0['physical_frame_id']),'header_ns':int(c0['header_ns'])} for w,c0,g0 in picks],'offsets':OFFSETS,'rows':out},indent=2,allow_nan=False)+'\n')
 print('DONE',len(out))
if __name__=='__main__':main()
