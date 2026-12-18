#!/usr/bin/env python3
"""Run the preregistered N1/H1 same-optimizer frozen sentinels."""
import argparse,csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from optimization.patch_registration import left_jacobian,skew
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components,NativeSurfaceScore

E1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
T8=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
E1GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
T8GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
OUT_NATIVE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native')
EVENTS=(('E1',16),('E1',26),('E1',46),('E1',65),('T8',1),('T8',45),('T8',89))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def gt_pose(dataset,frame,header_ns):
 if dataset=='E1':
  r=next(q for q in read(E1GT) if int(q['frame'])==frame)
  return np.array([float(r['gt_'+k]) for k in 'xyz']),Rotation.from_quat([float(r['gt_q'+k]) for k in 'xyzw']).as_matrix(),{'source':'E1 same-header gt_pairs.csv','gap_ms':float(r['gt_gap_ms'])}
 rows=read(T8GT);t=np.asarray([int(r['header_ns']) for r in rows],dtype=np.int64);k=int(np.searchsorted(t,header_ns));
 if k==0 or k==len(t):raise ValueError('GT extrapolation refused')
 a,b=rows[k-1],rows[k];gap=max(header_ns-int(a['header_ns']),int(b['header_ns'])-header_ns)/1e6
 if gap>30:raise ValueError(f'GT bracket too wide: {gap} ms')
 u=(header_ns-int(a['header_ns']))/(int(b['header_ns'])-int(a['header_ns']))
 pa=np.array([float(a[x]) for x in 'xyz']);pb=np.array([float(b[x]) for x in 'xyz']);qa=Rotation.from_quat([float(a['q'+x]) for x in 'xyzw']);qb=Rotation.from_quat([float(b['q'+x]) for x in 'xyzw']);q=Rotation.from_quat(qa.as_quat())
 # scipy Slerp handles shortest-arc quaternion interpolation.
 from scipy.spatial.transform import Slerp
 R=Slerp([0.,1.],Rotation.concatenate([qa,qb]))([u])[0].as_matrix()
 return pa*(1-u)+pb*u,R,{'source':'SIM-0 full-pose GT CSV, same Header, Slerp','bracket_ms':gap}
def errors(p,R,gp,gR):
 d=p-gp;h=gR[:,0].copy();h[2]=0;h/=np.linalg.norm(h);lat=np.array([-h[1],h[0],0.]);dr=(Rotation.from_matrix(gR).inv()*Rotation.from_matrix(R)).as_euler('xyz')
 return {'lateral_m':float(d@lat),'longitudinal_m':float(d@h),'xy_m':float(np.linalg.norm(d[:2])),'yaw_deg':float(np.degrees(dr[2]))}
def optimize(score,source,sp,sR,radius,geometric):
 # z=[translation metres, rotation-vector metres/radius]; left perturbation around frozen seed.
 def fun(z):
  delta=np.r_[z[:3],z[3:]/radius];s,g,diag=score.score_gradient(source,sp,sR,delta,geometric)
  return -s,-g*np.r_[np.ones(3),np.ones(3)/radius],diag
 calls=0;last={}
 def cb(z):
  nonlocal calls,last
  calls+=1;_,_,last=fun(z)
 t0=time.perf_counter();res=minimize(lambda z:fun(z)[:2],np.zeros(6),method='L-BFGS-B',jac=True,callback=cb,bounds=[(-1.5,1.5)]*3+[(-.08*radius,.08*radius)]*3,options={'maxiter':60,'ftol':1e-9,'gtol':1e-5,'maxls':20,'maxcor':10});ms=(time.perf_counter()-t0)*1000
 delta=np.r_[res.x[:3],res.x[3:]/radius];s,g,d=score.score_gradient(source,sp,sR,delta,geometric);R=Rotation.from_rotvec(delta[3:]).as_matrix()@sR;p=sp+delta[:3]
 return {'success':bool(res.success),'status':int(res.status),'message':str(res.message),'iterations':int(res.nit),'function_calls':int(res.nfev),'callback_calls':calls,'elapsed_ms':ms,'score':float(s),'gradient_norm_scaled':float(np.linalg.norm(g*np.r_[np.ones(3),np.ones(3)/radius])),'diagnostics':d,'pose_xyz':p.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),'delta':delta.tolist()}
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',required=True);ap.add_argument('--output',required=True);a=ap.parse_args();events=[]
 for dataset,eid in EVENTS:
  cap=E1 if dataset=='E1' else T8;r=next(q for q in read(cap) if int(q['event_id'])==eid);frame=int(r['physical_frame_id']);native_path=OUT_NATIVE/f'native_{dataset.lower()}_{frame}.json';native=json.loads(native_path.read_text())
  source=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);sp=np.array([float(r['seed_'+k]) for k in 'xyz']);sR=Rotation.from_quat([float(r['seed_q'+k]) for k in 'xyzw']).as_matrix();radius=float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1))))
  t0=time.perf_counter();components,counts=build_components(target);build_ms=(time.perf_counter()-t0)*1000;field=NativeSurfaceScore(native,components,source);gp,gR,gtmeta=gt_pose(dataset,frame,int(r['header_ns']))
  fits={}
  for name,geo in [('N1',False),('H1',True)]:fits[name]=optimize(field,source,sp,sR,radius,geo);fit=fits[name];R=Rotation.from_quat(fit['pose_qxyzw']).as_matrix();fit['gt_error']=errors(np.array(fit['pose_xyz']),R,gp,gR)
  result={'dataset':dataset,'event_id':eid,'frame':frame,'header_ns':r['header_ns'],'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'native_export_sha256':sha(native_path),'source_n':len(source),'roi_points_n':len(target),'seed_xyz':sp.tolist(),'seed_qxyzw':Rotation.from_matrix(sR).as_quat().tolist(),'gt_contract':gtmeta,'map_component_build_ms':build_ms,'map_component_counts':counts,'component_count':len(components),'direct7_identity_audit':field.identity_stats,'source_rms_radius_m':radius,'same_research_optimizer':{'name':'L-BFGS-B','budget':60,'physical_bounds_m_rad':[1.5,.08]},'fits':fits,'native_ndt':{'converged':native['converged'],'iterations':native['iterations'],'pose':native['native_pose'],'score':native['score'],'fitness':native['fitness'],'gt_error':errors(np.array(native['native_pose']['xyz']),Rotation.from_quat(native['native_pose']['qxyzw']).as_matrix(),gp,gR)}}
  events.append(result);print(dataset,frame,'components',len(components),'support',round(fits['H1']['diagnostics']['support_fraction'],3),'N1/H1 lateral',round(fits['N1']['gt_error']['lateral_m'],4),round(fits['H1']['gt_error']['lateral_m'],4),fits['H1']['status'],flush=True)
 report={'classification':'INSUFFICIENT_EVIDENCE','candidate':'H1 finite local surface modulation on exact native DIRECT7 Gaussian responses','same_optimizer_control':'N1 identical native response with same optimizer/bounds/seed','parameters':{'voxel_m':1.5,'min_component_points':4,'max_planarity_ratio':.15,'min_linearity_ratio':.05,'normal_knn':16,'normal_cosine':.8,'finite_radius_m':1.5,'sigma_floor_m':.05,'multilayer_gap_m':.01,'multilayer_min_side_points':4,'source_resolution_m':.8},'source_hashes':{'script':sha(__file__),'candidate':sha(ROOT/'research/adaptive_ndt_20261210/fa2/geometry/native_surface_score.py'),'capture_e1':sha(E1),'capture_t8':sha(T8),'gt_e1':sha(E1GT),'gt_t8':sha(T8GT)},'events':events}
 Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print('wrote',a.output)
if __name__=='__main__':main()
