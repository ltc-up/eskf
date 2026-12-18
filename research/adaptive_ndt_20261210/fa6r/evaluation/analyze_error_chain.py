#!/usr/bin/env python3
"""Exact-header Seed/Prior/Match/GT chain and window summaries for E1."""
import csv,json,math,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

ROOT=Path('/media/ltc/新加卷/autoeagle')
CAP=ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
GT=ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv'
SIMGT=ROOT/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
FA6=ROOT/'eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/e1_diagnostic.json'
P0GN=ROOT/'eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/p0_gn.json'
UDF=ROOT/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json'
UPDATES=ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/e1r_lidar_updates.json'
NDT=ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/results/native_ndt_replay.json'
GEOM=ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/results/geometry_qualification_recheck_14f50b1.json'
OUT=ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15'

def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(row,prefix):
 p=np.array([float(row[f'{prefix}_{k}']) for k in 'xyz'])
 q=np.array([float(row[f'{prefix}_q{k}']) for k in 'xyzw'])
 return p,Rotation.from_quat(q)
def interp_gt(data,tq):
 ts=np.array([int(r['header_ns']) for r in data],dtype=np.int64);k=int(np.searchsorted(ts,tq))
 if k==0 or k==len(ts):raise ValueError(f'GT extrapolation at {tq}')
 a,b=data[k-1],data[k];gap=max(tq-int(a['header_ns']),int(b['header_ns'])-tq)/1e6
 if gap>30:raise ValueError(f'GT bracket >30ms: {gap}')
 u=(tq-int(a['header_ns']))/(int(b['header_ns'])-int(a['header_ns']))
 pa=np.array([float(a[k]) for k in 'xyz']);pb=np.array([float(b[k]) for k in 'xyz'])
 qa=Rotation.from_quat([float(a['q'+k]) for k in 'xyzw']);qb=Rotation.from_quat([float(b['q'+k]) for k in 'xyzw'])
 q=Slerp([0.,1.],Rotation.concatenate([qa,qb]))([u])[0]
 return (pa*(1-u)+pb*u,q),gap

def errors(p,q,gp,gq):
 d=np.asarray(p)-gp;head=gq.apply([1.,0.,0.]);head[2]=0;head/=np.linalg.norm(head);lat=np.array([-head[1],head[0],0.])
 euler=(gq.inv()*q).as_euler('xyz',degrees=True)
 return {'lat_m':float(d@lat),'long_m':float(d@head),'xy_m':float(np.linalg.norm(d[:2])),'z_m':float(d[2]),'roll_deg':float(euler[0]),'pitch_deg':float(euler[1]),'yaw_deg':float(euler[2])}
def qpose(x):return np.array(x['xyz']),Rotation.from_quat(x['qxyzw'])
def abs_improve(seed,match):return abs(seed)-abs(match)
def main():
 cap=rows(CAP); gtrows=rows(GT);sim=rows(SIMGT); fa=json.load(open(FA6)); qual=json.load(open(GEOM)); qual_by={int(x['header_ns']):x['methods'] for x in qual['rows']}; p0gn=json.load(open(P0GN)); p0gn_by={int(x['header_ns']):x['fit'] for x in p0gn['events']}; udf=json.load(open(UDF)); upd={int(x['stamp_ns']):x for x in json.load(open(UPDATES))};ndt=json.load(open(NDT))
 if len(cap)!=69 or len(gtrows)!=69 or len(fa['events'])!=69:raise ValueError('E1 cardinality mismatch')
 gt={int(x['header_ns']):x for x in gtrows};fe={int(x['header_ns']):x for x in fa['events']};nrep=[{x['event_id']:x for x in rep} for rep in ndt['replicates']];udf_by={int(x['header_ns']):x for x in udf['results']};
 if len(udf_by)!=40:raise ValueError('NM4 UDF expected 40 exact frame results')
 out=[]
 for c in cap:
  h=int(c['header_ns']);sh=int(c['seed_header_ns']);g=gt[h];e=fe[h];(gsp,gsq),gapseed=interp_gt(sim,sh);gscan_p,gscan_q=pose(g,'gt');seed_p,seed_q=pose(c,'seed');seed_state=errors(seed_p,seed_q,gsp,gsq);seed_init=errors(seed_p,seed_q,gscan_p,gscan_q)
  # raw_innovation is measurement-minus-prior. header_position_correction is
  # the Kalman state correction and must not be subtracted from the NDT match.
  # Only XY raw innovation was archived, so this remains an XY-only proxy.
  u=upd.get(h);prior=None
  if u and 'raw_innovation_xy_m' in u:
   innovation=np.asarray(u['raw_innovation_xy_m'],float);mp=np.array([float(c['match_'+k]) for k in 'xyz']);pp=mp.copy();pp[:2]-=innovation;head=gscan_q.apply([1.,0.,0.]);head[2]=0;head/=np.linalg.norm(head);lat=np.array([-head[1],head[0],0.]);dd=pp-gscan_p
   prior={'xyz_xy_proxy':pp[:2].tolist(),'z_m':None,'qxyzw':None,'position_only':True,'lat_m':float(dd@lat),'long_m':float(dd@head),'xy_m':float(np.linalg.norm(dd[:2])),'yaw_deg':None,'raw_innovation_xy_m':innovation.tolist(),'header_position_correction_m':u.get('header_position_correction_m'),'source':'same-header NDT match minus archived raw_innovation_xy_m; XY-only diagnostic proxy, not a full pose'}
  methods={}
  # historical recorded NDT
  mp,mq=pose(c,'match');methods['N0_recorded']={'pose_xyz':mp.tolist(),'pose_qxyzw':mq.as_quat().tolist(),'valid':c['converged']=='1','status':'captured_converged' if c['converged']=='1' else 'captured_nonconverged','iterations':None,'errors':errors(mp,mq,gscan_p,gscan_q)}
  for ridx,name in enumerate(['N0_replay','N0_repeat'][:len(nrep)]):
   x=nrep[ridx][int(c['event_id'])];pp,qq=qpose(x['native_pose']);methods[name]={'pose_xyz':pp.tolist(),'pose_qxyzw':qq.as_quat().tolist(),'valid':bool(x['converged']),'status':'native_converged' if x['converged'] else 'native_nonconverged','iterations':x['iterations'],'score':x['score'],'fitness':x['fitness'],'repeat_delta_vs_recorded_m':x['pose_xyz_delta_vs_capture_m'],'errors':errors(pp,qq,gscan_p,gscan_q)}
  for name in ['G0','G1A','G1B','P0']:
   f=e['fits'][name];pp=np.asarray(f['pose_xyz']);qq=Rotation.from_quat(f['pose_qxyzw']);
   key='P0_LBFGSB' if name=='P0' else name;corrected=qual_by[h].get(name,{}) if name!='P0' else {}
   geo=corrected.get('geometry_qualification',{}).get('status',f.get('geometry',{}).get('status',f.get('geometry_qualification')));numerical=bool(f.get('numerical_convergence',False));engineering=bool(corrected.get('engineering_qualification',False)) if name!='P0' else False
   valid=engineering if name in ('G0','G1A','G1B') else bool(numerical and f.get('supported',0)>0)
   methods[key]={'pose_xyz':pp.tolist(),'pose_qxyzw':qq.as_quat().tolist(),'valid':valid,'engineering_qualified':engineering,'numerical_convergence':numerical,'geometry_status':geo,'status':f.get('status'),'iterations':f.get('iterations'),'errors':errors(pp,qq,gscan_p,gscan_q)}
  pf=p0gn_by[h];pp=np.asarray(pf['pose_xyz']);pq=Rotation.from_quat(pf['pose_qxyzw']);methods['P0_GN']={'pose_xyz':pp.tolist(),'pose_qxyzw':pq.as_quat().tolist(),'valid':bool(pf.get('numerical_convergence',False) and pf.get('supported',0)>0),'engineering_qualified':False,'numerical_convergence':bool(pf.get('numerical_convergence',False)),'geometry_status':'PARTIAL_DIRECTIONAL_INFORMATION' if pf.get('supported',0)>0 else 'NO_GEOMETRIC_INFORMATION','status':pf.get('status'),'iterations':pf.get('iterations'),'errors':errors(pp,pq,gscan_p,gscan_q)}
  ux=udf_by.get(h)
  if ux:
   pp=np.asarray(ux['pose_xyz']);qq=Rotation.from_quat(ux['pose_qxyzw']);methods['UDF']={'pose_xyz':pp.tolist(),'pose_qxyzw':qq.as_quat().tolist(),'valid':bool(ux['success']),'status':ux['message'],'iterations':ux['iterations'],'source_sha256':ux['source_sha256'],'map_sha256':ux['map_sha256'],'exact_source_match':sha(c['source_file'])==ux['source_sha256'],'exact_map_match':sha(c['map_file'])==ux['map_sha256'],'errors':errors(pp,qq,gscan_p,gscan_q)}
  true2=gscan_p[:2]-seed_p[:2];dt=sh-h;row={'event_id':int(c['event_id']),'frame':int(c['physical_frame_id']),'header_ns':h,'seed_header_ns':sh,'seed_minus_scan_ms':dt/1e6,'seed_header_relation':'later' if dt>0 else ('earlier' if dt<0 else 'equal'),'near_simultaneous_within_2ms':bool(abs(dt)<=2_000_000),'window':int(g['window']),'speed_mps':float(g['speed_mps']),'curvature_inv_m':float(g['curvature_inv_m']),'gt_gap_scan_ms':float(g['gt_gap_ms']),'gt_gap_seed_bracket_ms':gapseed,'seed_at_own_header_errors':seed_state,'seed_as_initial_vs_scan_gt_errors':seed_init,'prior':prior,'methods':methods}
  for name,m in methods.items():
   d=np.asarray(m['pose_xyz'])[:2]-seed_p[:2]; row.setdefault('method_diagnostics',{})[name]={'correction_xy_m':d.tolist(),'true_correction_xy_m':true2.tolist(),'correction_dot_true_m2':float(d@true2),'correction_direction_cosine':float(d@true2/(np.linalg.norm(d)*np.linalg.norm(true2))) if np.linalg.norm(d)*np.linalg.norm(true2)>1e-12 else None,'lateral_abs_improvement_vs_seed_m':abs(seed_init['lat_m'])-abs(m['errors']['lat_m']),'xy_improvement_vs_seed_m':seed_init['xy_m']-m['errors']['xy_m'],'lateral_abs_improvement_vs_prior_xy_proxy_m':abs(prior['lat_m'])-abs(m['errors']['lat_m']) if prior else None,'lateral_abs_improvement_vs_N0_recorded_m':abs(methods['N0_recorded']['errors']['lat_m'])-abs(m['errors']['lat_m'])}
  out.append(row)
 # flat and summary datasets retain failures and all endpoints
 flat=[]
 for r in out:
  for name,m in r['methods'].items():
   flat.append({'event_id':r['event_id'],'frame':r['frame'],'header_ns':r['header_ns'],'seed_header_ns':r['seed_header_ns'],'seed_minus_scan_ms':r['seed_minus_scan_ms'],'seed_header_relation':r['seed_header_relation'],'near_simultaneous_within_2ms':r['near_simultaneous_within_2ms'],'window':r['window'],'speed_mps':r['speed_mps'],'curvature_inv_m':r['curvature_inv_m'],'method':name,'valid':m['valid'],'engineering_qualified':m.get('engineering_qualified'),'geometry_status':m.get('geometry_status'),'status':m['status'],'numerical_convergence':m.get('numerical_convergence'),'exact_source_match':m.get('exact_source_match'),'exact_map_match':m.get('exact_map_match'),**m['errors'],'seed_state_lat_m':r['seed_at_own_header_errors']['lat_m'],'seed_state_long_m':r['seed_at_own_header_errors']['long_m'],'seed_state_xy_m':r['seed_at_own_header_errors']['xy_m'],'seed_state_z_m':r['seed_at_own_header_errors']['z_m'],'seed_state_roll_deg':r['seed_at_own_header_errors']['roll_deg'],'seed_state_pitch_deg':r['seed_at_own_header_errors']['pitch_deg'],'seed_state_yaw_deg':r['seed_at_own_header_errors']['yaw_deg'],'seed_initial_lat_m':r['seed_as_initial_vs_scan_gt_errors']['lat_m'],'seed_initial_long_m':r['seed_as_initial_vs_scan_gt_errors']['long_m'],'seed_initial_xy_m':r['seed_as_initial_vs_scan_gt_errors']['xy_m'],'seed_initial_z_m':r['seed_as_initial_vs_scan_gt_errors']['z_m'],'seed_initial_roll_deg':r['seed_as_initial_vs_scan_gt_errors']['roll_deg'],'seed_initial_pitch_deg':r['seed_as_initial_vs_scan_gt_errors']['pitch_deg'],'seed_initial_yaw_deg':r['seed_as_initial_vs_scan_gt_errors']['yaw_deg'],'prior_position_only_lat_m':r['prior']['lat_m'] if r['prior'] else None,'prior_position_only_xy_m':r['prior']['xy_m'] if r['prior'] else None,'lateral_abs_improvement_vs_seed_m':r['method_diagnostics'][name]['lateral_abs_improvement_vs_seed_m'],'lateral_abs_improvement_vs_prior_xy_proxy_m':r['method_diagnostics'][name]['lateral_abs_improvement_vs_prior_xy_proxy_m'],'xy_improvement_vs_seed_m':r['method_diagnostics'][name]['xy_improvement_vs_seed_m'],'lateral_abs_improvement_vs_N0_m':r['method_diagnostics'][name]['lateral_abs_improvement_vs_N0_recorded_m'],'iterations':m.get('iterations')})
 OUT.mkdir(exist_ok=True,parents=True)
 with (OUT/'seed_prior_match_gt.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
 (OUT/'seed_prior_match_gt.json').write_text(json.dumps({'contract':'all errors use same Scan Header full GT; seed state accuracy additionally interpolates full GT at seed Header; prior is XY-only Match minus same-event raw innovation. Kalman state correction is not used as innovation. Prior Z and attitude are unavailable.','prior_full_pose_available':False,'prior_xy_proxy_available':True,'rows':out},indent=2,allow_nan=False)+'\n')
 # Window/method tables, both all endpoints and method-valid only, plus common validity.
 summaries=[]
 for win in sorted({r['window'] for r in out}):
  wr=[r for r in out if r['window']==win]
  names=sorted(set(k for r in wr for k in r['methods']))
  allvalid={n:[r for r in wr if n in r['methods'] and r['methods'][n]['valid']] for n in names}
  core=('N0_replay','G0','G1A','G1B')
  common=[r for r in wr if all(n in r['methods'] and r['methods'][n]['valid'] for n in core)]
  for n in names:
   vals=allvalid[n]; allv=[r for r in wr if n in r['methods']]
   for subset,rr in [('all_endpoints',allv),('method_valid',vals),('common_valid', [r for r in common if n in r['methods']])]:
    for metric in ['lat_m','long_m','xy_m','z_m','roll_deg','pitch_deg','yaw_deg']:
     x=np.array([r['methods'][n]['errors'][metric] for r in rr],float)
     summaries.append({'window':win,'frames':len(wr),'method':n,'subset':subset,'metric':metric,'n':len(x),'valid_rate':len(vals)/len(allv) if allv else 0,'signed_median':float(np.median(x)) if len(x) else None,'absolute_p50':float(np.median(np.abs(x))) if len(x) else None,'absolute_p95':float(np.percentile(np.abs(x),95)) if len(x) else None,'rmse':float(np.sqrt(np.mean(x*x))) if len(x) else None,'paired_lat_improvement_vs_seed_median':float(np.median([r['method_diagnostics'][n]['lateral_abs_improvement_vs_seed_m'] for r in rr])) if len(rr) else None,'paired_lat_improvement_vs_N0_median':float(np.median([r['method_diagnostics'][n]['lateral_abs_improvement_vs_N0_recorded_m'] for r in rr])) if len(rr) else None})
 with (OUT/'window_summary.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(summaries[0]));w.writeheader();w.writerows(summaries)
 timing={'later_exact':sum(r['seed_header_relation']=='later' for r in out),'earlier_exact':sum(r['seed_header_relation']=='earlier' for r in out),'equal':sum(r['seed_header_relation']=='equal' for r in out),'within_2ms':sum(r['near_simultaneous_within_2ms'] for r in out)}
 print('frames',len(out),'seed timing',timing,'UDF exact',sum('UDF'in r['methods'] and r['methods']['UDF']['exact_source_match'] and r['methods']['UDF']['exact_map_match'] for r in out),'prior position-only',sum(r['prior'] is not None for r in out))
 print('wrote',OUT/'seed_prior_match_gt.csv')
if __name__=='__main__':main()
