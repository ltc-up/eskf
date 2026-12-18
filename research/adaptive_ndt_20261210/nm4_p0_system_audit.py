#!/usr/bin/env python3
"""Read-only NM4 GT/time-contract and inherited full-system baseline audit."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
sys.path.insert(0,str(Path(__file__).parent))
import e1_geometry
E1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10')
SIM1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm4_frontend_system_2026-12-11')
def csvread(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def med(a):return float(np.median(a))
def main():
 cap=csvread(E1/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv');gt=csvread(E1/'analysis/gt_pairs.csv');updates=json.loads((E1/'analysis/e1r_lidar_updates.json').read_text());trans=json.loads((E1/'analysis/e1r_transfer.json').read_text())
 assert len(cap)==len(gt)==len(updates)==len(trans['rows'])==69
 byh={int(x['header_ns']):x for x in gt};byu={int(x['stamp_ns']):x for x in updates}
 assert len(byh)==len(byu)==69
 t,p,q,speed,curv=e1_geometry.gt();v=np.gradient(p[:,:2],t,axis=0);vnorm=np.linalg.norm(v,axis=1);v=v/np.maximum(vnorm[:,None],1e-9)
 tq=np.array([int(x['header_ns'])*1e-9 for x in cap]);gpos=np.column_stack([np.interp(tq,t,p[:,j]) for j in range(3)]);grot=Slerp(t,Rotation.from_quat(q))(tq);idx=np.searchsorted(t,tq).clip(1,len(t)-1);gtgap=(t[idx]-t[idx-1])*1000
 rows=[]
 for i,c in enumerate(cap):
  h=int(c['header_ns']);g=byh[h];u=byu[h];assert u['frame']==c['physical_frame_id'] and u['acceptance']=='ACCEPT'
  pos=np.array([float(c['match_'+a]) for a in 'xyz']);prior=pos.copy();prior[:2]-=u['raw_innovation_xy_m'];sp=np.array([float(c['seed_'+a]) for a in 'xyz'])
  assert np.linalg.norm(gpos[i]-np.array([float(g['gt_'+a]) for a in 'xyz']))<1e-6
  qa=grot[i];head=qa.apply([1,0,0])[:2];head/=np.linalg.norm(head);vel=v[idx[i]];d=pos[:2]-gpos[i,:2];dp=prior[:2]-gpos[i,:2]
  lat=lambda x,z:float(np.dot(x,[-z[1],z[0]]))
  r={'frame':int(c['physical_frame_id']),'window':int(g['window']),'scan_header_ns':h,'seed_minus_scan_ms':(int(c['seed_header_ns'])-h)/1e6,'gt_gap_ms':float(gtgap[i]),'speed_mps':float(g['speed_mps']),'attitude_velocity_tangent_angle_deg':float(np.degrees(np.arccos(np.clip(np.dot(head,vel),-1,1)))),'match_lateral_att_m':lat(d,head),'match_lateral_vel_m':lat(d,vel),'prior_lateral_att_m':lat(dp,head),'prior_lateral_vel_m':lat(dp,vel),'match_long_att_m':float(d@head),'prior_long_att_m':float(dp@head),'stored_match_lateral_diff_m':lat(d,head)-float(g['match_gt_lat_m']),'stored_prior_lateral_diff_m':lat(dp,head)-trans['rows'][i]['header_prior_lat_m'],'innovation_xy_m':u['raw_innovation_xy_m'],'scan_header_prior_source':'match minus same-event raw innovation; before current LiDAR update'}
  rows.append(r)
 bywin={}
 for w in range(7):
  z=[r for r in rows if r['window']==w];bywin[str(w)]={'n':len(z),'frames':[r['frame'] for r in z],'speed_mps_median':med([r['speed_mps'] for r in z]),'match_abs_lateral_att_median_m':med([abs(r['match_lateral_att_m']) for r in z]),'prior_abs_lateral_att_median_m':med([abs(r['prior_lateral_att_m']) for r in z]),'match_abs_lateral_vel_median_m':med([abs(r['match_lateral_vel_m']) for r in z]),'prior_abs_lateral_vel_median_m':med([abs(r['prior_lateral_vel_m']) for r in z]),'match_signed_long_att_median_m':med([r['match_long_att_m'] for r in z]),'attitude_velocity_angle_deg_median':med([r['attitude_velocity_tangent_angle_deg'] for r in z])}
 shifts={}
 for dt in [.001,.002,.005]:
  pp=np.column_stack([np.interp(tq+dt,t,p[:,j]) for j in range(3)]);shifts[str(dt)]={'median_m':med(np.linalg.norm(pp[:,:2]-gpos[:,:2],axis=1)),'max_m':float(np.max(np.linalg.norm(pp[:,:2]-gpos[:,:2],axis=1)))}
 full={}
 for name in ['ekf_ndt_omp_full2','eskf_ndt_omp_full2']:
  d=json.loads((SIM1/name/'core_metrics.json').read_text())['estimators'][name];full[name]={k:d[k] for k in ['output_count','valid_gt_pairs','coverage_fraction_vs_gt_time','xy_rmse_m','longitudinal_rmse_m','lateral_rmse_m','yaw_rmse_deg','xy_position_error_m','lateral_error_m','longitudinal_error_m','yaw_error_deg']};full[name]['high_speed_bend']=d['segments']['high_speed_bend']
 result={'e1_exact_header_joins':69,'atomic_lidar_accepted':69,'seed_header_later_than_scan':sum(r['seed_minus_scan_ms']>0 for r in rows),'gt_gap_ms_max':float(np.max(gtgap)),'attitude_velocity_tangent_angle_deg_p50_p95':[float(np.percentile([r['attitude_velocity_tangent_angle_deg'] for r in rows],q)) for q in [50,95]],'stored_e1_eval_match_lateral_max_abs_diff_m':max(abs(r['stored_match_lateral_diff_m']) for r in rows),'stored_e1_transfer_prior_lateral_max_abs_diff_m':max(abs(r['stored_prior_lateral_diff_m']) for r in rows),'time_shift_sensitivity_not_error_bound':shifts,'windows':bywin,'sim1_full_baseline':full,'rows':rows}
 OUT.mkdir(exist_ok=True,parents=True);(OUT/'p0_system_audit.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
if __name__=='__main__':main()
