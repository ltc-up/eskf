#!/usr/bin/env python3
"""Validate first-order block-deletion influence against preselected real re-aligns."""
import csv,json,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import spearmanr
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results')
def skew(v):x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
def native_gradient(data):
 cells={tuple(c['key']):c for c in data['gaussian_cells']}; d2=float(data['gauss_d2']); rows=[]; pose=data['native_pose'];t=np.asarray(pose['xyz']);R=Rotation.from_quat(pose['qxyzw']).as_matrix()
 for p in data['point_support']:
  x=np.asarray(p['world']);g=np.zeros(3)
  for a in p['associations']:
   key=tuple(np.floor(np.asarray(a['mean'])/1.5).astype(int));c=cells.get(key)
   if c is None:continue
   mu=np.asarray(c['mean']);I=np.asarray(c['inverse_covariance_row_major']).reshape(3,3);g+=d2*float(a['response'])*(I@(x-mu))
  rows.append((x,g))
 return rows

def pose_matrix(p):return np.block([[Rotation.from_quat(p['qxyzw']).as_matrix(),np.asarray(p['xyz'])[:,None]],[np.zeros((1,3)),np.ones((1,1))]])
def left_log(Tnew,Told):
 D=Tnew@np.linalg.inv(Told);R=D[:3,:3];w=Rotation.from_matrix(R).as_rotvec();th=np.linalg.norm(w)
 if th<1e-8:Vinv=np.eye(3)-.5*skew(w)+(1/12)*skew(w)@skew(w)
 else:W=skew(w);Vinv=np.eye(3)-.5*W+(1/th**2-(1+np.cos(th))/(2*th*np.sin(th)))*(W@W)
 return np.r_[Vinv@D[:3,3],w]
def main():
 ndoc=json.load(open(ARCH/'uncertainty/ndt_direction_information.json')); csvrows=list(csv.DictReader(open(ARCH/'uncertainty/block_realign_results.csv'))); gtrows={(x['dataset'],int(x['frame']),x['tier'],x['kind']):x for x in ndoc['block_realignments']}; out=[]; frame_metrics=[]
 for fr in ndoc['native_frames']:
  data=json.load(open(ARCH/'native'/f"native_{fr['dataset'].lower()}_{fr['frame']}.json")); t=np.asarray(data['native_pose']['xyz']);R=Rotation.from_quat(data['native_pose']['qxyzw']).as_matrix();ang=Rotation.from_matrix(R).as_euler('XYZ'); eps=1e-6;Jw=np.column_stack([Rotation.from_euler('XYZ',ang+np.eye(3)[i]*eps).as_matrix()@R.T for i in range(3)])
  # Convert rotation derivative matrices to spatial angular velocity columns.
  Jomega=np.column_stack([Rotation.from_matrix(Rotation.from_euler('XYZ',ang+np.eye(3)[i]*eps).as_matrix()@R.T).as_rotvec()/eps for i in range(3)])
  A=np.block([[np.eye(3),skew(t)@Jomega],[np.zeros((3,3)),Jomega]])
  He=np.asarray(data['support']['hessian_native_coordinates_row_major']).reshape(6,6);Hcost=-.5*(He+He.T);Hleft=np.linalg.solve(A.T,Hcost)@np.linalg.inv(A)
  L=float(data['rms_lever_arm_m']);D=np.diag([1,1,1,L,L,L]);Hs=np.linalg.solve(D.T,Hleft)@np.linalg.inv(D);Hs=.5*(Hs+Hs.T);eig=np.linalg.eigvalsh(Hs);cond=float(np.linalg.cond(Hs))
  point=native_gradient(data); by={}
  for x,g in point:
   key=tuple(np.floor(x/5.).astype(int));by.setdefault(key,np.zeros(6));by[key]+=np.r_[g,np.cross(x,g)]
  fullp=pose_matrix(data['native_pose']); frrows=[r for r in csvrows if r['dataset']==fr['dataset'] and int(r['frame'])==int(fr['frame'])]; local=[]
  for r in frrows:
   if r['kind'] not in ('world_block','random_count_control'):continue
   if r['kind']=='world_block':
    key=tuple(json.loads(r['block_key_5m']));gb=by.get(key,np.zeros(6))
    # g_scaled = D^{-T} g_left; linear response solves H_scaled dz = g_scaled.
    gs=np.linalg.solve(D.T,gb); pred=np.linalg.solve(Hs,gs) if eig.min()>0 else np.full(6,np.nan)
   else:pred=np.full(6,np.nan)
   rj=json.load(open(ARCH/'uncertainty/block_runs'/f"{r['dataset']}_{r['frame']}_{r['tier']}_{r['kind']}.json")); gtrow=gtrows[(r['dataset'],int(r['frame']),r['tier'],r['kind'])];actual=left_log(pose_matrix(rj['native_pose']),fullp);actuals=actual*np.r_[1,1,1,L,L,L]
   pnorm=float(np.linalg.norm(pred)) if np.isfinite(pred).all() else None;anorm=float(np.linalg.norm(actuals));cos=float(pred@actuals/(np.linalg.norm(pred)*anorm)) if pnorm and anorm>1e-12 else None
   row={'dataset':fr['dataset'],'frame':fr['frame'],'tier':r['tier'],'kind':r['kind'],'deleted_points':int(r['deleted_points']),'deleted_fraction':float(r['deleted_fraction']),'predicted_scaled_tangent_m':pred.tolist() if pnorm is not None else None,'actual_scaled_tangent_m':actuals.tolist(),'predicted_norm_m':pnorm,'actual_norm_m':anorm,'direction_cosine':cos,'curvature_min_eigen_per_m2':float(eig.min()),'curvature_condition_number':cond,'block_gradient_native_tangent':gb.tolist() if r['kind']=='world_block' else None,'gt_xy_error_m':gtrow['error']['xy_m'],'gt_lateral_error_m':gtrow['error']['lateral_m']}
   local.append(row);out.append(row)
  world=[r for r in local if r['kind']=='world_block'];rand=[r for r in local if r['kind']=='random_count_control'];maxw=max((x['actual_norm_m'] for x in world),default=0);maxr=max((x['actual_norm_m'] for x in rand),default=0)
  frame_metrics.append({'dataset':fr['dataset'],'frame':fr['frame'],'fitness':fr['native']['fitness'],'score':fr['native']['score'],'coverage':fr['native']['coverage_fraction'],'minimum_scaled_curvature':float(eig.min()),'max_world_delete_tangent_m':maxw,'max_random_delete_tangent_m':maxr,'gt_xy_error_m':fr['native']['error']['xy_m'],'gt_abs_lateral_error_m':abs(fr['native']['error']['lateral_m']),'gt_abs_yaw_error_deg':abs(fr['native']['error']['yaw_deg'])})
 worlds=[x for x in out if x['kind']=='world_block' and x['predicted_norm_m'] is not None];spearman={}
 for met in ('fitness','score','coverage','minimum_scaled_curvature','max_world_delete_tangent_m'):
  a=np.array([x[met] for x in frame_metrics]);b=np.array([x['gt_abs_lateral_error_m'] for x in frame_metrics]);s=spearmanr(a,b);spearman[met]={'rho':float(s.statistic),'p_two_sided':float(s.pvalue)}
 pred=np.array([x['predicted_norm_m'] for x in worlds]);actual=np.array([x['actual_norm_m'] for x in worlds]);cos=np.array([x['direction_cosine'] for x in worlds if x['direction_cosine'] is not None]);corr=spearmanr(pred,actual)
 result={'classification':'INSUFFICIENT_EVIDENCE','semantics':'first-order score-Hessian deletion sensitivity in common map-left SE(3) tangent, scaled rotations by source RMS lever arm; not covariance','coordinate_transform':'native PCL Euler Hessian transformed to left tangent using local Jacobian at terminal; ignore second-coordinate-derivative term, so approximation is local','frames':frame_metrics,'metrics_vs_absolute_lateral_GT_error':spearman,'world_block_prediction_validation':{'n':len(worlds),'spearman_predicted_vs_actual_magnitude':float(corr.statistic),'spearman_p':float(corr.pvalue),'median_direction_cosine':float(np.median(cos)) if len(cos) else None,'positive_direction_fraction':float(np.mean(cos>0)) if len(cos) else None,'median_predicted_m':float(np.median(pred)),'median_actual_m':float(np.median(actual)),'median_abs_magnitude_error_m':float(np.median(np.abs(pred-actual))),'median_predicted_actual_ratio':float(np.median(pred/np.maximum(actual,1e-12)))} ,'block_deletions':out,'interpretation':'Do not treat local influence as calibrated position covariance. Real re-alignments include reassociation and nonlinear basin changes. Seven correlated sentinels cannot calibrate error probabilities; fitness and curvature correlations are descriptive only.'}
 (OUT/'uncertainty_influence_validation.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
