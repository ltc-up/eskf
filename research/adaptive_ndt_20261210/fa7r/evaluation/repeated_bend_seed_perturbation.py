#!/usr/bin/env python3
"""Repeat the historical fixed seed perturbation design on both passes of one bend."""
import csv,json,hashlib,subprocess,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa7/evaluation'))
import seed_perturbation_diagnostic as old
BASE=Path('/media/ltc/新加卷/autoeagle');OUT=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15';E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt';CAP=E1/'capture/capture_index_precise.csv';GT=E1.parent/'analysis/gt_pairs.csv'
FRAMES=[1170,1911]
def rows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def write(p,rr):
 if rr:
  with p.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for x in rr for k in x)));w.writeheader();w.writerows(rr)
def main():
 OUT.mkdir(parents=True,exist_ok=True);cap=rows(CAP);gtrows=rows(GT);out=[]
 for fid in FRAMES:
  c=next(x for x in cap if int(x['physical_frame_id'])==fid);g=next(x for x in gtrows if int(x['frame'])==fid);src=old.pcd.read_pcd_xyz(c['source_file']);target=old.pcd.read_pcd_xyz(c['map_file']);p0=np.array([float(c['seed_'+k]) for k in 'xyz']);q0=Rotation.from_quat([float(c['seed_q'+k]) for k in 'xyzw']);gp=np.array([float(g['gt_'+k]) for k in 'xyz']);gq=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);field_comps,field_stats=old.build_components(target);field=old.ContinuousGeometryField(field_comps,grouping='consistent');msha=hashlib.sha256(Path(c['map_file']).read_bytes()).hexdigest();um=old.UDFMETA.get(msha)
  if um is None:udf,um=old.build_udf_field(OUT/f'udf_repeat_bend_{fid}.json',target,src,(p0,q0))
  else:udf=old.UDFField(um)
  scene={'frame':fid,'header_ns':int(c['header_ns']),'map_sha256':msha,'source_sha256':hashlib.sha256(Path(c['source_file']).read_bytes()).hexdigest()};print('scene',scene,flush=True)
  for typ,val in old.OFFSETS:
   if typ=='none':p2=p0;q2=q0
   elif typ=='lat_m':p2=p0+val*gq.apply([0.,1.,0.]);q2=q0
   else:p2=p0;q2=Rotation.from_euler('z',np.deg2rad(val))*q0
   for method in ('NDT','UDF','G1B'):
    if method=='NDT':
     path=OUT/f'repeat_bend_ndt_{fid}_{typ}_{str(val).replace("-","m").replace(".","p")}.json';cmd=[str(old.NATIVE),c['map_file'],c['source_file'],str(path),*(str(float(x)) for x in p2),*(str(float(x)) for x in q2.as_quat()),str(fid),'summary'];subprocess.run(cmd,text=True,capture_output=True,check=True);n=json.loads(path.read_text());pose=n['native_pose'];fit={'pose_xyz':pose['xyz'],'pose_qxyzw':pose['qxyzw'],'iterations':n['iterations'],'optimizer_success':n['converged'],'status':n.get('exit_reason'),'objective':n.get('score'),'gt_error':old.metric_errors(np.array(pose['xyz']),Rotation.from_quat(pose['qxyzw']),gp,gq)}
    else:fit=old.optimize(method,src,target,(p2,q2),(gp,gq),field=field,udf=udf)
    out.append({**scene,'method':method,'perturbation_type':typ,'perturbation_value':val,'seed_header_ns':int(c['seed_header_ns']),'initial_position_xyz':p2.tolist(),'initial_quaternion_xyzw':q2.as_quat().tolist(),'initial_gt_lat_m':old.metric_errors(p2,q2,gp,gq)['lat_m'],'final_position_xyz':fit['pose_xyz'],'final_quaternion_xyzw':fit['pose_qxyzw'],'final_gt_lateral_m':fit['gt_error']['lat_m'],'final_gt_longitudinal_m':fit['gt_error']['long_m'],'final_gt_xy_m':fit['gt_error']['xy_m'],'final_gt_yaw_deg':fit['gt_error']['yaw_deg'],'final_from_nominal_seed_xy_m':float(np.linalg.norm(np.asarray(fit['pose_xyz'])[:2]-p0[:2])),'iterations':fit.get('iterations'),'optimizer_success':fit.get('optimizer_success'),'status':fit.get('status'),'objective':fit.get('objective'),'udf_grid_sha256':um.get('grid_sha256'),'scope':'diagnostic repeat-pass seed basin; no GT-based step selection'})
 write(OUT/'repeat_bend_seed_perturbation.csv',out)
 summary=[]
 for fid in FRAMES:
  for method in ('NDT','UDF','G1B'):
   xs=[x for x in out if x['frame']==fid and x['method']==method];xy=np.array([x['final_position_xyz'][:2] for x in xs]);summary.append({'frame':fid,'method':method,'n':len(xs),'xy_endpoint_spread_max_m':float(np.max(np.linalg.norm(xy[:,None,:]-xy[None,:,:],axis=2))),'lateral_error_range_m':float(np.ptp([x['final_gt_lateral_m'] for x in xs])),'base_converged_count':sum(x['optimizer_success'] is True for x in xs),'all_trials':len(xs)})
 (OUT/'repeat_bend_seed_perturbation_summary.json').write_text(json.dumps({'frames':FRAMES,'physical_identity':'FA7 windows 4 and 6 are same bend; 118.6s and 197.7s passes','offset_design':old.OFFSETS,'rows':summary,'interpretation':'endpoint convergence and stable bias are separated; use GT only for post-run scoring'},indent=2,allow_nan=False)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
