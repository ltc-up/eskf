#!/usr/bin/env python3
"""Recheck FA5 status facts and trace G1/G2 on identical frozen poses."""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField,_compact,_cap,_smoothstep
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration
FA3=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
FA2=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
FA5=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
class Trace(Registration):
 def __init__(self,*a,**kw):super().__init__(*a,**kw);self.evals=[];self.accepted=[]
 def value_gradient(self,z):
  f,g=super().value_gradient(z);q=self._cache[3];z=np.asarray(z,float)
  self.evals.append({'z':z.tolist(),'f':float(f),'g':np.asarray(g).tolist(),'supported':int(q.supported.sum()),'pair_count':int(q.pair_count),'planes':int(q.plane_used.sum()),'query_ms':float(q.query_ms)})
  return f,g
 def traced_solve(self,maxiter=60):
  f0,g0=self.value_gradient(np.zeros(6))
  def cb(z):
   f,g=self.value_gradient(z);self.accepted.append({'z':np.asarray(z).tolist(),'f':float(f),'g':g.tolist()})
  start=time.perf_counter();ans=minimize(self.value_gradient,np.zeros(6),method='L-BFGS-B',jac=True,bounds=self.bounds.tolist(),callback=cb,options={'maxiter':maxiter,'maxls':20,'ftol':1e-10,'gtol':1e-5,'maxcor':12})
  z=np.asarray(ans.x,float);f,g=self.value_gradient(z);q=self._cache[3];L=self.L;R=Rotation.from_rotvec(z[3:]/L).as_matrix()@self.seed_R;t=self.seed_t+z[:3]
  return {'scipy_success':bool(ans.success),'scipy_status':int(ans.status),'message':str(ans.message),'iterations':int(ans.nit),'evaluations':int(ans.nfev),'cost':float(f),'gradient':np.asarray(g).tolist(),'supported':int(q.supported.sum()),'pose_xyz':t.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),'z':z.tolist(),'elapsed_ms':(time.perf_counter()-start)*1000,'eval_trace':self.evals,'accepted_trace':self.accepted}
def fixed_cross(field,source,seed_t,seed_R,z):
 x,J=_pose(source,seed_t,seed_R,np.asarray(z),max(1e-6,float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1))))))
 qa=field.query(x,'G1');qb=field.query(x,'G2')
 ga=np.einsum('ni,nij->j',qa.gradient,J)/len(source);gb=np.einsum('ni,nij->j',qb.gradient,J)/len(source)
 dg=qb.gradient-qa.gradient;dc=qb.cost-qa.cost
 # count locally visible labels under each partition
 pairs=[]
 for xi in x:
  js=field.tree.query_ball_point(xi,2.0) if field.tree is not None else []
  pairs.append((len(set(field.structure[j] for j in js)),len(js)))
 return {'cost_G1':float(qa.cost.mean()),'cost_G2':float(qb.cost.mean()),'cost_delta_mean':float(dc.mean()),'cost_delta_max_abs':float(np.abs(dc).max(initial=0)),
  'gradient_total_G1':ga.tolist(),'gradient_total_G2':gb.tolist(),'gradient_total_delta_norm':float(np.linalg.norm(gb-ga)),
  'per_point_gradient_delta_max':float(np.linalg.norm(dg,axis=1).max(initial=0)),'points_gradient_delta_gt_1e6':int((np.linalg.norm(dg,axis=1)>1e-6).sum()),
  'support_G1':int(qa.supported.sum()),'support_G2':int(qb.supported.sum()),'pair_count':qa.pair_count,
  'points_with_multiple_visible_structures':int(sum(a>1 for a,_ in pairs)),'median_visible_structures':float(np.median([a for a,_ in pairs]))}
def main():
 OUT.mkdir(parents=True,exist_ok=True)
 archived=json.loads((FA3/'results/candidate_alignments.json').read_text())
 old=json.loads((FA5/'results/candidate_alignments.json').read_text())
 oldidx={(e['dataset'],int(e['frame'])):e for e in old['events']}
 rows=[];traces=[]
 for e in archived['events']:
  ds=e['dataset'];frame=int(e['frame']);native_path=FA2/f'native/native_{ds.lower()}_{frame}.json';native=json.loads(native_path.read_text());source=pcd.read_pcd_xyz(e['source_path']);target=pcd.read_pcd_xyz(e['map_path']);components,stats=build_components(target)
  field=ContinuousGeometryField(components,native);seed_t=np.asarray(e['seed_xyz']);seed_R=Rotation.from_quat(e['seed_qxyzw']).as_matrix()
  fits={}; allzs=[]
  for arm in ('G1','G2'):
   reg=Trace(field,source,seed_t,seed_R,arm);fit=reg.traced_solve(60);gt_t,gt_R,contract=gt_pose(ds,frame,int(e['header_ns']));fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R);fit['gt_contract']=contract;fit['arm']=arm;fit['accepted_trace']=reg.accepted
   fits[arm]=fit;allzs.extend([np.zeros(6),np.asarray(fit['z'])]+[np.asarray(a['z']) for a in reg.accepted]+[np.asarray(v['z']) for v in reg.evals])
  # Cross-evaluate identical poses, independently of each arm's actual trajectory.
  positions=[];seen=set()
  for z in allzs:
   key=np.asarray(z,dtype='<f8').tobytes()
   if key in seen:continue
   seen.add(key);positions.append({'z':z.tolist(),'cross':fixed_cross(field,source,seed_t,seed_R,z)})
  # A/B grouping effect at same observed terminal poses.
  fixed={}
  for label,z in [('G1_terminal',np.asarray(fits['G1']['z'])),('G2_terminal',np.asarray(fits['G2']['z']))]:
   x,_=_pose(source,seed_t,seed_R,z,Trace(field,source,seed_t,seed_R,'G1').L);fa=field.query(x,'G1');fb=field.query(x,'G1')
   fb=ContinuousGeometryField(components,native,grouping='consistent').query(x,'G1')
   fixed[label]={'group_fix_cost_delta_abs_max':float(np.abs(fb.cost-fa.cost).max(initial=0)),'group_fix_gradient_delta_max':float(np.linalg.norm(fb.gradient-fa.gradient,axis=1).max(initial=0)),'points_changed_cost_gt_1e12':int((np.abs(fb.cost-fa.cost)>1e-12).sum()),'points_changed_gradient_gt_1e6':int((np.linalg.norm(fb.gradient-fa.gradient,axis=1)>1e-6).sum())}
  base=oldidx[(ds,frame)]
  rec={'dataset':ds,'frame':frame,'event_id':e['event_id'],'header_ns':e['header_ns'],'source_path':e['source_path'],'map_path':e['map_path'],'source_n':len(source),'map_n':len(target),'components_n':len(components),'component_stats':stats,'source_sha256':sha(e['source_path']),'map_sha256':sha(e['map_path']),'native_sha256':sha(native_path),'stored_fa5':{a:{'status':base['fits'][a]['status'],'iterations':base['fits'][a]['iterations'],'converged':base['fits'][a]['converged'],'pose_xyz':base['fits'][a]['pose_xyz'],'gt_error':base['fits'][a]['gt_error']} for a in ('G1','G2')},'rerun':fits,'identical_pose_cross_evaluation':positions,'grouping_same_pose':fixed}
  rows.append({'dataset':ds,'frame':frame,'event_id':e['event_id'],'source_n':len(source),'component_n':len(components),'G1_old_status':base['fits']['G1']['status'],'G2_old_status':base['fits']['G2']['status'],'G1_rerun_status':fits['G1']['message'],'G2_rerun_status':fits['G2']['message'],'G1_iters':fits['G1']['iterations'],'G2_iters':fits['G2']['iterations'],'G1_lat':fits['G1']['gt_error']['lateral_m'],'G2_lat':fits['G2']['gt_error']['lateral_m'],'G1_eval_calls':fits['G1']['evaluations'],'G2_eval_calls':fits['G2']['evaluations'],'max_G2_minus_G1_pose_translation_same_eval':max((float(np.linalg.norm(np.asarray(a['z'][:3])-np.asarray(b['z'][:3]))) for a in fits['G1']['eval_trace'] for b in fits['G2']['eval_trace'] if np.array_equal(a['z'],b['z'])),default=0)})
  traces.append(rec);(OUT/'numerical_trace_partial.json').write_text(json.dumps({'classification':'NUMERICAL_DIAGNOSTIC','rows':rows,'traces':traces},indent=2,allow_nan=False)+'\n');print(ds,frame,'G1/G2',fits['G1']['iterations'],fits['G2']['iterations'],fits['G1']['message'],fits['G2']['message'],'lat',fits['G1']['gt_error']['lateral_m'],fits['G2']['gt_error']['lateral_m'],flush=True)
 with (OUT/'numerical_trace_summary.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 (OUT/'numerical_trace.json').write_text(json.dumps({'classification':'NUMERICAL_DIAGNOSTIC','rows':rows,'traces':traces},indent=2,allow_nan=False)+'\n');print('DONE trace')
if __name__=='__main__':main()
