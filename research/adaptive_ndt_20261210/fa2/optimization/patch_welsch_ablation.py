#!/usr/bin/env python3
"""One frozen-scale Welsch contrast against existing FA1 Patch alignments."""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField
from optimization.patch_registration import skew,left_jacobian
CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
OLD=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results/e1_gaussian_patch_sentinel.json')
EVENTS=(16,26,46,65);S=1.0
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def err(p,R,g):
 gp=np.array([float(g['gt_'+k]) for k in 'xyz']);gR=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);d=(p-gp)[:2];h=gR.apply([1,0,0])[:2];h/=np.linalg.norm(h);lat=np.array([-h[1],h[0]]);dr=(gR.inv()*Rotation.from_matrix(R)).as_euler('xyz');return {'lateral_m':float(d@lat),'longitudinal_m':float(d@h),'xy_m':float(np.linalg.norm(d)),'yaw_deg':float(np.degrees(dr[2]))}
def fun(x,source,sp,sR,field):
 R=Rotation.from_rotvec(x[3:]).as_matrix()@sR;p=sp+x[:3];rot=source@R.T;y=rot+p;E,g,D=field.query_energy_gradient(y);w=np.exp(-.5*(D/S)**2);loss=S*S*(-np.expm1(-.5*(D/S)**2));ge=g*w[:,None];gt=ge.mean(axis=0);J=-np.asarray([skew(v) for v in rot]);Jw=np.einsum('nij,jk->nik',J,left_jacobian(x[3:]));gr=np.einsum('ni,nij->j',ge,Jw)/len(source);return float(loss.mean()),np.r_[gt,gr]
def main():
 ap=__import__('argparse').ArgumentParser();ap.add_argument('--output',required=True);a=ap.parse_args();cap={int(r['event_id']):r for r in rows(CAP)};gt={int(r['frame']):r for r in rows(GT)};old={int(r['event_id']):r for r in json.load(open(OLD))['results']};out=[]
 for eid in EVENTS:
  r=cap[eid];frame=int(r['physical_frame_id']);source=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);sp=np.array([float(r['seed_'+k]) for k in 'xyz']);sR=Rotation.from_quat([float(r['seed_q'+k]) for k in 'xyzw']).as_matrix();field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8)
  start=time.perf_counter();res=minimize(fun,np.zeros(6),args=(source,sp,sR,field),method='L-BFGS-B',jac=True,bounds=[(-1.5,1.5)]*3+[(-.08,.08)]*3,options={'maxiter':60,'ftol':1e-9,'gtol':1e-5,'maxls':20,'maxcor':10});elapsed=(time.perf_counter()-start)*1000;w=res.x[3:];R=Rotation.from_rotvec(w).as_matrix()@sR;p=sp+res.x[:3];cost,g=fun(res.x,source,sp,sR,field);oldr=old[eid];result={'event_id':eid,'frame':frame,'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'source_n':len(source),'status':int(res.status),'message':str(res.message),'optimizer_success':bool(res.success),'iterations':int(res.nit),'function_calls':int(res.nfev),'elapsed_ms':elapsed,'final_welsch_mean_loss_m2':cost,'final_gradient_norm':float(np.linalg.norm(g)),'pose_xyz':p.tolist(),'pose_quaternion_xyzw':Rotation.from_matrix(R).as_quat().tolist(),'gt_error_body_lateral':err(p,R,gt[frame]),'historical_patch':{k:{'optimizer_success':v['solution']['success'],'status':v['solution']['status'],'iterations':v['solution']['iterations'],'cost_m2':v['solution']['cost_m2'],'gt_error':v['gt_error']} for k,v in oldr['alignments'].items()},'seed_pose':{'xyz':sp.tolist(),'qxyzw':Rotation.from_matrix(sR).as_quat().tolist()},'field_parameters':{'voxel_m':1.5,'minimum_component_points':4,'normal_knn':16,'neighbor_centers':32,'radius_m':1.5},'welsch_scale_m':S}
  out.append(result);print(frame,result['optimizer_success'],result['iterations'],round(result['elapsed_ms'],1),result['gt_error_body_lateral']['lateral_m'],flush=True)
 report={'classification':'VALID_NEGATIVE' if not any(abs(x['gt_error_body_lateral']['lateral_m'])+0.01 < abs(x['historical_patch']['quadratic']['gt_error']['lateral_m']) for x in out) else 'INSUFFICIENT_EVIDENCE','loss_definition':'rho=s^2*(1-exp(-d^2/(2*s^2))); psi=d*exp(-d^2/(2*s^2))','scale_m':S,'scale_basis':'frozen historical FA1 Huber delta=1m; no GT tuning','same_optimizer_budget':{'name':'L-BFGS-B','max_iterations':60,'ftol':1e-9,'gtol':1e-5,'maxls':20,'bounds_translation_m':1.5,'bounds_rotation_rad':.08},'input_hashes':{'script':sha(__file__),'capture':sha(CAP),'gt':sha(GT),'historical_patch_result':sha(OLD)},'results':out};Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print('wrote',a.output)
if __name__=='__main__':main()
