#!/usr/bin/env python3
"""Re-evaluate UDF oracle directions and estimate-derived local correction at NDT poses."""
import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa7.evaluation.same_pose_objective_analysis import UDFField,NDTField,apply_right,se3_right_delta,metric_errors
BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15';OUT=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15'
CAP=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
UDFMETA=BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json'
def rows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rs):
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rs for k in r)));w.writeheader();w.writerows(rs)
def sha(p):
 p=Path(p)
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def safe_cos(a,b):
 n=np.linalg.norm(a)*np.linalg.norm(b);return float(np.dot(a,b)/n) if n>1e-15 else None
def make_scaled_step(z,scale=.01):
 n=float(np.linalg.norm(z))
 return np.zeros(6) if n<1e-15 else scale*z/n
def main():
 OUT.mkdir(parents=True,exist_ok=True)
 data=json.loads((ARCH/'objective_profiles/same_pose_objectives.json').read_text())
 frames=data['frames'];cap={int(r['physical_frame_id']):r for r in rows(CAP)}
 umeta=json.loads(UDFMETA.read_text());fields={x['map_sha256']:x for x in umeta['fields']}
 nman=json.loads((ARCH/'native_exports/manifest.json').read_text());nexports={x['map_sha256']:json.loads(Path(x['export_path']).read_text()) for x in nman['maps']}
 out=[]
 for fr in sorted(frames,key=lambda x:x['header_ns']):
  ndt=fr['poses']['ndt_match'];gt=fr['poses']['gt'];P=(np.asarray(ndt['xyz'],float),Rotation.from_quat(ndt['qxyzw']));G=(np.asarray(gt['xyz'],float),Rotation.from_quat(gt['qxyzw']))
  radius=float(fr['source_rms_lever_arm_m']);ep=fr['evaluations']['ndt_match']['UDF'];g=np.asarray(ep['gradient_right_body'],float);gscaled=np.r_[g[:3],g[3:]/radius]
  xi_gt=se3_right_delta(P,G);zgt=np.r_[xi_gt[:3],radius*xi_gt[3:]]
  oracle_full=make_scaled_step(zgt)
  axis_names=('lateral','longitudinal','height','roll','pitch','yaw')
  axis_indices=(1,0,2,3,4,5)
  oracle_axes=[(f'oracle_{n}_only',make_scaled_step(np.eye(6)[i]*zgt[i])) for n,i in zip(axis_names,axis_indices)]
  u1=make_scaled_step(-gscaled);proj=np.zeros(6);proj[1]=-gscaled[1];proj[5]=-gscaled[5];u2=make_scaled_step(proj)
  # Inputs are frozen, identity-checked at the same capture row used by FA7.
  c=cap[int(fr['frame'])];source=pcd.read_pcd_xyz(c['source_file']);target=pcd.read_pcd_xyz(c['map_file'])
  if len(source)!=fr['source_points'] or sha(c['source_file'])!=fr['source_sha256'] or sha(c['map_file'])!=fr['map_sha256']:raise ValueError(f'P2 input identity mismatch frame {fr["frame"]}')
  u=UDFField(fields[fr['map_sha256']]);e_udf0=u.evaluate(P,source)
  ne=NDTField.__new__(NDTField);exp=nexports[fr['map_sha256']];ne.export=exp;ne.source=source;ne.d1=float(exp['gauss_d1']);ne.d2=float(exp['gauss_d2']);cells=exp['gaussian_cells'];ne.keys=np.asarray([x['key'] for x in cells],np.int32);ne.means=np.asarray([x['mean'] for x in cells],float);ne.icov=np.asarray([x['inverse_covariance_row_major'] for x in cells],float).reshape(-1,3,3);ne.key_to_i={tuple(k):i for i,k in enumerate(ne.keys)};ne.identity_audit={}
  e_ndt0=ne.evaluate(P,source)
  trials=[('oracle_full_6d',oracle_full,True),*((n,z,True) for n,z in oracle_axes),('udf_gradient_full_6d',u1,False),('udf_gradient_lateral_yaw',u2,False)]
  for name,zstep,is_oracle in trials:
   xi=np.r_[zstep[:3],zstep[3:]/radius];trial=apply_right(P,xi);eu=u.evaluate(trial,source);en=ne.evaluate(trial,source);err0=metric_errors(P[0],P[1],G[0],G[1]);err1=metric_errors(trial[0],trial[1],G[0],G[1])
   row={'window':fr['window'],'physical_scene':{1:'bend_A',2:'straight',4:'bend_B_lap1',6:'bend_B_lap2'}[fr['window']],'physical_frame_id':fr['frame'],'event_id':fr['event_id'],'header_ns':fr['header_ns'],'method':name,'oracle_direction_used_to_construct_step':is_oracle,'scaled_step_norm_m':float(np.linalg.norm(np.r_[xi[:3],radius*xi[3:]])),'step_body_translation_xyz_m':xi[:3].tolist(),'step_body_rotation_rpy_rad':xi[3:].tolist(),'step_body_rotation_deg':(Rotation.from_rotvec(xi[3:]).as_euler('xyz',degrees=True)).tolist(),'udf_gradient_norm_scaled':float(np.linalg.norm(gscaled)),'gradient_direction_alignment':safe_cos(-gscaled,zstep),'udf_objective_before':float(e_udf0['value']),'udf_objective_after':float(eu['value']),'udf_objective_delta':float(eu['value']-e_udf0['value']),'ndt_negative_score_before':float(e_ndt0['value']),'ndt_negative_score_after':float(en['value']),'ndt_score_loss_delta':float(en['value']-e_ndt0['value']),'ndt_score_change':float(-(en['value']-e_ndt0['value'])),'udf_grid_support_before':int(e_udf0['support']),'udf_grid_support_after':int(eu['support']),'udf_support_fraction_before':float(e_udf0['support_fraction']),'udf_support_fraction_after':float(eu['support_fraction']),'ndt_supported_source_count_before':int(e_ndt0['support']),'ndt_supported_source_count_after':int(en['support']),'lateral_error_before_m':err0['lat_m'],'lateral_error_after_m':err1['lat_m'],'lateral_abs_improvement_m':abs(err0['lat_m'])-abs(err1['lat_m']),'longitudinal_error_before_m':err0['long_m'],'longitudinal_error_after_m':err1['long_m'],'longitudinal_abs_improvement_m':abs(err0['long_m'])-abs(err1['long_m']),'xy_error_before_m':err0['xy_m'],'xy_error_after_m':err1['xy_m'],'xy_abs_improvement_m':err0['xy_m']-err1['xy_m'],'yaw_error_before_deg':err0['yaw_deg'],'yaw_error_after_deg':err1['yaw_deg'],'yaw_abs_improvement_deg':abs(err0['yaw_deg'])-abs(err1['yaw_deg']),'oracle':is_oracle}
   row['finite_step_norm_check_pass']=abs(row['scaled_step_norm_m']-.01)<1e-10
   out.append(row)
  # Central directional derivative check validates the scale/SE(3) direction map.
  for label,zstep in [('U1',u1),('U2',u2)]:
   xi=np.r_[zstep[:3],zstep[3:]/radius];eps=1e-5
   fp=u.evaluate(apply_right(P,eps*xi),source)['value'];fm=u.evaluate(apply_right(P,-eps*xi),source)['value'];fd=(fp-fm)/(2*eps);analytic=float(g@xi)
   for row in out[-len(trials):]:
    if row['physical_frame_id']==fr['frame'] and row['method']==('udf_gradient_full_6d' if label=='U1' else 'udf_gradient_lateral_yaw'):
     row['finite_difference_directional_derivative']=float(fd);row['analytic_directional_derivative']=analytic;row['fd_abs_error']=abs(float(fd)-analytic);row['fd_relative_error']=abs(float(fd)-analytic)/max(abs(analytic),1e-8)
 writecsv(OUT/'udf_direction_decomposition.csv',out)
 # Structured directional summary: positive lateral improvement means reduction in absolute GT error.
 summary=[]
 for m in sorted({x['method'] for x in out}):
  rr=[x for x in out if x['method']==m]
  summary.append({'method':m,'n':len(rr),'udf_objective_decrease_count':sum(x['udf_objective_delta']<0 for x in rr),'udf_objective_decrease_fraction':float(np.mean([x['udf_objective_delta']<0 for x in rr])),'lateral_improvement_count':sum(x['lateral_abs_improvement_m']>0 for x in rr),'lateral_improvement_median_cm':float(np.median([x['lateral_abs_improvement_m'] for x in rr])*100),'longitudinal_improvement_median_cm':float(np.median([x['longitudinal_abs_improvement_m'] for x in rr])*100),'xy_improvement_median_cm':float(np.median([x['xy_abs_improvement_m'] for x in rr])*100),'yaw_abs_improvement_median_deg':float(np.median([x['yaw_abs_improvement_deg'] for x in rr])),'ndt_score_loss_median':float(np.median([x['ndt_score_loss_delta'] for x in rr])),'max_udf_support_loss':int(max(x['udf_grid_support_before']-x['udf_grid_support_after'] for x in rr)),'mean_fd_rel_error':float(np.mean([x.get('fd_relative_error',0) for x in rr if 'fd_relative_error' in x])) if any('fd_relative_error' in x for x in rr) else None})
 (OUT/'udf_direction_summary.json').write_text(json.dumps({'unit_step_definition':'right-body SE(3), z=[rho_xyz_m, source_RMS_radius_m*phi_xyz_rad], 0.01m Euclidean scaled norm','sign_convention':'positive absolute error improvement is abs(error_before)-abs(error_after); positive means improved','rows':summary},indent=2,allow_nan=False)+'\n')
 print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
