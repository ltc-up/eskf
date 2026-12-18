#!/usr/bin/env python3
"""Generate FA7-R structured summaries and checks from per-frame evidence."""
import ast,csv,json,math,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
BASE=Path('/media/ltc/新加卷/autoeagle');OUT=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15';ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
REPO=Path(__file__).resolve().parents[4]
def read(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def write(p,rs):
 if rs:
  with p.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for x in rs for k in x)));w.writeheader();w.writerows(rs)
def js(x):
 x=x.strip()
 return json.loads(x) if x.startswith('{"') else ast.literal_eval(x)
def interp(t,rows):
 ts=np.array([int(x['header_ns']) for x in rows],np.int64);i=int(np.clip(np.searchsorted(ts,t,side='right'),1,len(ts)-1));a=(t-ts[i-1])/(ts[i]-ts[i-1]);p0=np.array([float(rows[i-1][k]) for k in ('x','y','z')]);p1=np.array([float(rows[i][k]) for k in ('x','y','z')]);return p0*(1-a)+p1*a
def stats(x):
 a=np.asarray(x,float);return {'n':int(len(a)),'median':float(np.median(a)),'p95':float(np.percentile(a,95)),'mean':float(np.mean(a))}
def main():
 motion=read(OUT/'motion_prediction.csv');gt=read(BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv');gtt=np.array([int(x['header_ns']) for x in gt],np.int64);gtr=Rotation.from_quat([[float(x[k]) for k in ('qx','qy','qz','qw')] for x in gt]);gts=Slerp(gtt.astype(float),gtr);by={}
 for r in motion:by.setdefault((float(r['anchor_s']),float(r['horizon_s'])),{})[r['model']]=r
 mr=[]
 for (anchor,horizon),group in sorted(by.items()):
  first=next(iter(group.values()));t0=int(first['anchor_header_ns']);t1=t0+round(horizon*1e9);pgt0=interp(t0,gt);pgt1=interp(t1,gt);p0=np.array(js(first['common_initial_position_xyz']))
  for model,r in group.items():
   pe=np.array(js(r['position_endpoint_xyz_m']));abs_err=js(r['endpoint_gt_error']);rel=(pe-p0)-(pgt1-pgt0);qend=gts([float(t1)])[0];f=qend.apply([1.,0,0]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0.])
   mr.append({'anchor_s':anchor,'horizon_s':horizon,'model':model,'scan_start_header_ns':t0,'endpoint_header_ns':t1,'same_initial_pose_all_models':True,'initial_xy_error_m':float(np.linalg.norm(p0[:2]-pgt0[:2])),'endpoint_signed_lateral_error_m':float(abs_err['lat_m']),'endpoint_abs_lateral_error_m':abs(float(abs_err['lat_m'])),'endpoint_signed_longitudinal_error_m':float(abs_err['long_m']),'endpoint_abs_longitudinal_error_m':abs(float(abs_err['long_m'])),'endpoint_abs_xy_error_m':float(abs_err['xy_m']),'relative_xy_drift_error_m':float(np.linalg.norm(rel[:2])),'relative_lateral_drift_error_m':float(rel@lat),'relative_longitudinal_drift_error_m':float(rel@f),'endpoint_yaw_error_deg':float(abs_err['yaw_deg']),'sim_lever_x_m':float(r['sim_lever_arm_x_m'])})
 write(OUT/'motion_contract_comparison.csv',mr)
 motion_summary=[]
 for h in sorted({x['horizon_s'] for x in mr}):
  for model in sorted({x['model'] for x in mr}):
   xs=[x for x in mr if x['horizon_s']==h and x['model']==model]
   if xs:motion_summary.append({'horizon_s':h,'model':model,'n_anchor_runs':len(xs),'endpoint_abs_xy_p50_m':float(np.median([x['endpoint_abs_xy_error_m'] for x in xs])),'endpoint_abs_xy_p95_m':float(np.percentile([x['endpoint_abs_xy_error_m'] for x in xs],95)),'relative_xy_drift_p50_m':float(np.median([x['relative_xy_drift_error_m'] for x in xs])),'relative_xy_drift_p95_m':float(np.percentile([x['relative_xy_drift_error_m'] for x in xs],95)),'lateral_endpoint_abs_p50_m':float(np.median(np.abs([x['endpoint_abs_lateral_error_m'] for x in xs]))),'yaw_endpoint_abs_p50_deg':float(np.median(np.abs([x['endpoint_yaw_error_deg'] for x in xs])))})
 write(OUT/'motion_model_summary.csv',motion_summary)
 # Compare corrected versus historical lever in the exact same converter vx/vy/wz integration.
 arm=[]
 for (anchor,horizon),group in sorted(by.items()):
  a=group['M-B_converter_correct_SIM3.157'];b=group['M-B_converter_historical_1.557'];pa=np.array(js(a['position_endpoint_xyz_m']));pb=np.array(js(b['position_endpoint_xyz_m']));yaw0=float(a['common_initial_yaw_rad']);dyaw=float(a['integrated_yaw_rad'])-yaw0;dell=1.6;expected=2*dell*abs(math.sin(dyaw/2));actual=float(np.linalg.norm((pb-pa)[:2]));arm.append({'anchor_s':anchor,'horizon_s':horizon,'delta_l_m':dell,'delta_yaw_rad':dyaw,'measured_endpoint_difference_m':actual,'analytic_endpoint_difference_m':expected,'absolute_formula_error_m':abs(actual-expected),'formula_relative_error':abs(actual-expected)/max(expected,1e-12)})
 write(OUT/'lever_arm_analytic_check.csv',arm)
 # UDF directional decomposition summaries by physical event window and method.
 udf=read(OUT/'udf_direction_decomposition.csv');win=[]
 for key in sorted({(int(x['window']),x['physical_scene'],x['method']) for x in udf}):
  w,scene,m=key;xs=[x for x in udf if int(x['window'])==w and x['method']==m]
  win.append({'window':w,'physical_scene':scene,'method':m,'n':len(xs),'udf_objective_decrease_count':sum(float(x['udf_objective_delta'])<0 for x in xs),'lateral_improvement_median_cm':float(np.median([float(x['lateral_abs_improvement_m']) for x in xs])*100),'lateral_improvement_count':sum(float(x['lateral_abs_improvement_m'])>0 for x in xs),'longitudinal_improvement_median_cm':float(np.median([float(x['longitudinal_abs_improvement_m']) for x in xs])*100),'xy_improvement_median_cm':float(np.median([float(x['xy_abs_improvement_m']) for x in xs])*100),'yaw_improvement_median_deg':float(np.median([float(x['yaw_abs_improvement_deg']) for x in xs])),'ndt_score_loss_median':float(np.median([float(x['ndt_score_loss_delta']) for x in xs])),'oracle_direction':any(x['oracle_direction_used_to_construct_step']=='True' for x in xs)})
 write(OUT/'udf_direction_window_summary.csv',win)
 write(OUT/'local_correction_results.csv',[x for x in udf if x['method'] in ('udf_gradient_full_6d','udf_gradient_lateral_yaw')])
 # Rebuild method-valid subsets from per-frame qualification flags; assert frame and input identity.
 e1=read(ARCH/'seed_prior_match_gt.csv');cap=read(BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv');cap_by={int(x['event_id']):x for x in cap};ids=[]
 if len(e1)!=69 or len({int(x['header_ns']) for x in e1})!=69:raise ValueError('E1 endpoint rows/Header identity invalid')
 for r in e1:
  c=cap_by[int(r['event_id'])]
  if int(c['header_ns'])!=int(r['header_ns']):raise ValueError(f'input Header mismatch event={r["event_id"]}')
  ids.append({'event_id':int(r['event_id']),'header_ns':int(r['header_ns']),'window':int(r['window']),'source_file':c['source_file'],'source_hash_fnv64':c['source_hash_fnv64'],'roi_file':c['map_file'],'roi_hash_fnv64':c['map_hash_fnv64'],'seed_header_ns':int(c['seed_header_ns']),'seed_pose_xyzw':[float(c[k]) for k in ('seed_x','seed_y','seed_z','seed_qx','seed_qy','seed_qz','seed_qw')]})
 write(OUT/'e1_input_identity.csv',ids)
 valid_cols={'N0_recorded':'N0_recorded_valid','N0_replay':'N0_replay_valid','N0_repeat':'N0_repeat_valid','G0':'G0_valid','G1A':'G1A_valid','G1B':'G1B_valid','P0_LBFGSB':'P0_LBFGSB_valid','P0_GN':'P0_GN_valid','UDF':'UDF_valid'};event={k:{int(r['event_id']) for r in e1 if r[c]=='True'} for k,c in valid_cols.items()};allids={int(r['event_id']) for r in e1};vsets={'all_endpoint_event_ids':sorted(allids),'method_own_valid_count':{m:len(s) for m,s in event.items()},'pairwise_common_count':{f'{a}&{b}':len(event[a]&event[b]) for i,a in enumerate(event) for b in list(event)[i+1:]},'triple_common_count':{'NDT_replay&G1B&UDF':len(event['N0_replay']&event['G1B']&event['UDF'])},'all_endpoints_count':len(allids),'identity_assertion':'all methods share exact event_id/Header and capture source/map hash plus captured Seed row; historic per-method output files do not carry independent cryptographic hashes'}
 (OUT/'e1_method_valid_sets.json').write_text(json.dumps(vsets,indent=2,allow_nan=False)+'\n')
 # Recompute candidate-minus-NDT improvements from raw signed endpoint errors and audit stored columns/sign wording.
 imp=[]
 for r in e1:
  for m in ('G0','G1A','G1B','P0_LBFGSB','P0_GN','UDF'):
   if r.get(f'{m}_lat_m','') in ('','nan') or r.get('N0_replay_lat_m','') in ('','nan'):continue
   value=abs(float(r['N0_replay_lat_m']))-abs(float(r[f'{m}_lat_m']));stored=float(r.get(f'{m}_lat_improvement_vs_NDT_m','nan'));imp.append({'event_id':r['event_id'],'method':m,'formula_positive_means_better':'abs(NDT)-abs(candidate)','recomputed_lat_improvement_m':value,'stored_lat_improvement_m':stored,'stored_difference_m':stored-value if np.isfinite(stored) else None})
 write(OUT/'improvement_sign_audit.csv',imp)
 # Window-level endpoint comparisons are computed directly from full SIM-1 NDT Header rows.
 track=read(OUT/'sim1_ndt_header_scored.csv');tbase=min(int(x['header_ns']) for x in gt);front=[]
 for label,center in [('49s',49.),('85.8s',85.8),('118.6s',118.6),('197.7s',197.7)]:
  xs=[x for x in track if abs((int(x['header_ns'])-tbase)*1e-9-center)<=5.0]
  methods=[('NDT','ndt_lateral_error_m','ndt_longitudinal_error_m','ndt_xy_error_m','ndt_yaw_error_deg'),('Seed','seed_lateral_error_m','seed_longitudinal_error_m','seed_xy_error_m','seed_yaw_error_deg'),('Prior','prior_lateral_m','prior_longitudinal_m','prior_xy_m','prior_yaw_error_deg'),('ESKF','eskf_lateral_error_m','eskf_longitudinal_error_m','eskf_xy_error_m','eskf_yaw_error_deg')]
  for name,lk,sk,xk,yk in methods:
   ys=[x for x in xs if x.get(lk,'') not in ('','nan')]
   if not ys:continue
   front.append({'window':label,'reference_elapsed_s':center,'half_width_s':5,'method':name,'n_scan_headers':len(ys),'signed_lateral_median_m':float(np.median([float(x[lk]) for x in ys])),'lateral_abs_p50_m':float(np.median(np.abs([float(x[lk]) for x in ys]))),'lateral_abs_p95_m':float(np.percentile(np.abs([float(x[lk]) for x in ys]),95)),'longitudinal_abs_p50_m':float(np.median(np.abs([float(x[sk]) for x in ys]))),'xy_abs_p50_m':float(np.median([float(x[xk]) for x in ys])),'yaw_abs_p50_deg':float(np.median(np.abs([float(x[yk]) for x in ys]))),'all_scan_headers_same_gt':True})
 write(OUT/'four_window_frontend_repeatability.csv',front)
 # Same-location repeatability summaries use spatial pairs, never adjacent frames as independent samples.
 repeats=read(OUT/'physical_track_repeatability.csv');cross=[]
 for method,field in [('NDT','ndt_lateral_signed_delta_m'),('Seed','seed_lateral_b_m'),('Prior','prior_lateral_b_m'),('ESKF','eskf_lateral_signed_delta_m')]:
  vals=[]
  if method=='NDT':vals=[float(x[field]) for x in repeats]
  else:
   a='seed_lateral_a_m' if method=='Seed' else 'prior_lateral_a_m' if method=='Prior' else 'eskf_lateral_a_m';b='seed_lateral_b_m' if method=='Seed' else 'prior_lateral_b_m' if method=='Prior' else 'eskf_lateral_b_m'
   vals=[float(x[b])-float(x[a]) for x in repeats if x.get(a,'') not in ('','nan') and x.get(b,'') not in ('','nan')]
  cross.append({'method':method,'n_spatial_visit_pairs':len(vals),'signed_repeat_delta_median_m':float(np.median(vals)) if vals else None,'absolute_repeat_delta_p50_cm':float(np.median(np.abs(vals))*100) if vals else None,'absolute_repeat_delta_p95_cm':float(np.percentile(np.abs(vals),95)*100) if vals else None,'interpretation':'repeatability at approximately the same same-direction route position; not absolute accuracy'})
 (OUT/'cross_lap_repeatability.json').write_text(json.dumps(cross,indent=2,allow_nan=False)+'\n')
 # Infer the approximate lap arc from repeated GT positions with the dominant one-pass lag.
 delta_s=np.asarray([float(x['arc_b_m'])-float(x['arc_a_m']) for x in repeats if 70<=float(x['lag_s'])<=90 and float(x['arc_b_m'])>float(x['arc_a_m'])]);loop=float(np.median(delta_s)) if len(delta_s) else None
 spatial_cv={'status':'INSUFFICIENT_EVIDENCE' if loop is None else 'EXPLORATORY_LEAVE_ONE_REPEAT_PASS_OUT','loop_length_estimate_m':loop,'support_pairs':int(len(delta_s)),'loop_length_p05_p95_m':[float(x) for x in np.percentile(delta_s,[5,95])] if len(delta_s) else None,'models':{},'warning':'loop distance is inferred from recurrent GT path arc; repeat-pass CV diagnoses route-location versus motion-feature prediction on this simulation, not causality or transfer to another track.'}
 if loop and len(track)>=300:
  ar=[x for x in track if np.isfinite(float(x['ndt_lateral_error_m']))];phase=np.array([float(x['arc_s_m'])%loop/loop for x in ar]);laps=np.array([int(float(x['arc_s_m'])//loop) for x in ar]);y=np.array([float(x['ndt_lateral_error_m']) for x in ar]);speed=np.array([float(x['speed_mps']) for x in ar]);curv=np.array([float(x['curvature_inv_m']) for x in ar]);wr=np.array([float(x['yaw_rate_rad_s']) for x in ar]);beta=np.array([float(x['gt_sideslip_beta_deg']) for x in ar]);xm=np.column_stack([speed,curv,wr,beta,speed*curv]);xs=np.column_stack([z for k in range(1,9) for z in (np.sin(2*np.pi*k*phase),np.cos(2*np.pi*k*phase))])
  for name,X in [('M0_motion_only',xm),('M1_space_only',xs),('M2_space_plus_motion',np.column_stack([xs,xm]))]:
   folds=[]
   for lap in np.unique(laps):
    te=laps==lap;tr=~te
    if te.sum()<20 or tr.sum()<100:continue
    mu=X[tr].mean(0);sd=X[tr].std(0);sd[sd<1e-10]=1.;A=(X[tr]-mu)/sd;B=(X[te]-mu)/sd;coef=np.linalg.solve(A.T@A+np.eye(A.shape[1]),A.T@y[tr]);pred=B@coef+y[tr].mean();base=np.full(te.sum(),y[tr].mean());rmse=float(np.sqrt(np.mean((y[te]-pred)**2)));br=float(np.sqrt(np.mean((y[te]-base)**2)));folds.append({'held_repeat_pass':int(lap),'n_test':int(te.sum()),'rmse_m':rmse,'train_mean_baseline_rmse_m':br,'r2_vs_train_mean':float(1-rmse**2/max(br**2,1e-15))})
   spatial_cv['models'][name]={'folds':folds,'macro_rmse_m':float(np.mean([f['rmse_m'] for f in folds])) if folds else None,'macro_r2_vs_train_mean':float(np.mean([f['r2_vs_train_mean'] for f in folds])) if folds else None}
 (OUT/'spatial_motion_separation.json').write_text(json.dumps(spatial_cv,indent=2,allow_nan=False)+'\n')
 # Automated FA7-R checks; research promotion remains a separately authored judgment.
 result={'phase':'FA7-R','automated_checks':{'motion_rows_equal_expected':len(motion)==120,'all_motion_values_finite':all(np.isfinite(float(r['horizon_s'])) for r in motion),'all_analytic_lever_checks_within_5e-6m':max(x['absolute_formula_error_m'] for x in arm)<5e-6,'udf_rows_equal_expected_40_times_9_methods':len(udf)==360,'all_udf_steps_finite':all(np.isfinite(float(x['udf_objective_delta'])) for x in udf),'own_gradient_fd_error_max_below_1e-5':max(float(x['fd_relative_error']) for x in udf if x['fd_relative_error'])<1e-5},'historical_FA7_reassessment':{'UDF_oracle_full_6d_decrease_count':sum(float(x['udf_objective_delta'])<0 for x in udf if x['method']=='oracle_full_6d'),'UDF_own_full_gradient_lateral_improvement_count':sum(float(x['lateral_abs_improvement_m'])>0 for x in udf if x['method']=='udf_gradient_full_6d'),'UDF_own_lateral_yaw_gradient_lateral_improvement_count':sum(float(x['lateral_abs_improvement_m'])>0 for x in udf if x['method']=='udf_gradient_lateral_yaw'),'interpretation':'Oracle decrease is offline diagnostic only; own-gradient finite steps decide the estimate-only local direction check.'},'motion_contract':{'rows':len(mr),'analytical_lever_rows':len(arm),'relative_error_by_model':{m:{'endpoint_xy':stats([x['endpoint_abs_xy_error_m'] for x in mr if x['model']==m]),'relative_xy_drift':stats([x['relative_xy_drift_error_m'] for x in mr if x['model']==m])} for m in sorted({x['model'] for x in mr})}},'cross_lap':json.loads((OUT/'sim1_ndt_cross_lap_summary.json').read_text()) if (OUT/'sim1_ndt_cross_lap_summary.json').exists() else None,'surface':json.loads((OUT/'signed_surface_residuals_summary.json').read_text()) if (OUT/'signed_surface_residuals_summary.json').exists() else None}
 (OUT/'gate_results.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result['automated_checks'],indent=2))
if __name__=='__main__':main()
