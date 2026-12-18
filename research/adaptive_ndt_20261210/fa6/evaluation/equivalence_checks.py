#!/usr/bin/env python3
"""A/B/C/D fixed-pose math checks and repeated deterministic optimizer probes."""
import hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField,_compact,_cap,_smoothstep,CAP_M2
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose
FA3=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/candidate_alignments.json');FA2=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native');FA5=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/candidate_alignments.json');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def direct_single(field,x,q):
 pi,ci=field._pairs(x);b,gb=_compact(x[pi]-field.centers[ci],2.0);use=b>0;pi,ci,b,gb=pi[use],ci[use],b[use],gb[use];cnt=np.bincount(pi,minlength=len(x));ids=np.flatnonzero(cnt==1);lookup=np.full(len(x),-1,int);lookup[pi]=np.arange(len(pi));ix=lookup[ids]
 if not len(ids):return {'points':0,'max_cost_error':0.,'max_gradient_error':0.}
 d=x[ids]-field.centers[ci[ix]];n=field.axes[ci[ix]];r=np.einsum('ij,ij->i',d,n);loss=r*r;gl=2*r[:,None]*n;h,dh=_smoothstep(b[ix]);ell=_cap(loss);dl=CAP_M2**2/(CAP_M2+loss)**2;ec=h*ell+(1-h)*CAP_M2;gc=h[:,None]*dl[:,None]*gl+((ell-CAP_M2)*dh)[:,None]*gb[ix]
 return {'points':len(ids),'max_cost_error':float(np.max(np.abs(q.cost[ids]-ec),initial=0)),'max_gradient_error':float(np.max(np.linalg.norm(q.gradient[ids]-gc,axis=1),initial=0))}
def main():
 events=json.load(open(FA3))['events'];old={(e['dataset'],int(e['frame'])):e for e in json.load(open(FA5))['events']};out=[]
 for e in events:
  ds=e['dataset'];fr=int(e['frame']);npth=FA2/f'native_{ds.lower()}_{fr}.json';native=json.load(open(npth));src=pcd.read_pcd_xyz(e['source_path']);target=pcd.read_pcd_xyz(e['map_path']);components,_=build_components(target);field=ContinuousGeometryField(components,native);seed=np.asarray(e['seed_xyz']);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix();fitold=old[(ds,fr)]['fits'];poses={'seed':np.zeros(6)}
  for a in ('G1','G2'):
   p=fitold[a]['pose_xyz'];q=fitold[a]['pose_qxyzw'];R=Rotation.from_quat(q).as_matrix();L=max(1e-6,float(np.sqrt(np.mean(np.sum((src-src.mean(0))**2,axis=1)))));rot=Rotation.from_matrix(R@sR.T).as_rotvec();poses[a+'_terminal']=np.r_[np.asarray(p)-seed,rot*L]
  sorted_components=sorted(components,key=lambda c:(tuple(c['key']),tuple(np.asarray(c['mean'],float)),tuple(np.asarray(c['normal'],float))))
  canonical=ContinuousGeometryField(sorted_components,native)
  no_native=ContinuousGeometryField(components,None)
  checks=[]
  for name,z in poses.items():
   x,_=_pose(src,seed,sR,z,field_L(src));qa=field.query(x,'G1');qg2=field.query(x,'G2');qc=canonical.query(x,'G1');qd=no_native.query(x,'G2')
   checks.append({'pose':name,'A_G1_cost_mean':float(qa.cost.mean()),'G2_cost_mean':float(qg2.cost.mean()),'A_vs_G2_cost_max_abs':float(np.abs(qa.cost-qg2.cost).max(initial=0)),'A_vs_G2_grad_max_norm':float(np.linalg.norm(qa.gradient-qg2.gradient,axis=1).max(initial=0)),'A_vs_C_sorted_order_cost_max_abs':float(np.abs(qa.cost-qc.cost).max(initial=0)),'A_vs_C_sorted_order_grad_max_norm':float(np.linalg.norm(qa.gradient-qc.gradient,axis=1).max(initial=0)),'A_vs_D_no_gaussian_cost_max_abs':float(np.abs(qa.cost-qd.cost).max(initial=0)),'A_vs_D_no_gaussian_grad_max_norm':float(np.linalg.norm(qa.gradient-qd.gradient,axis=1).max(initial=0)),'single_active_component_direct_formula':direct_single(field,x,qa)})
  rec={'dataset':ds,'frame':fr,'source_n':len(src),'component_count':len(components),'native_parent_components':int(field.has_native.sum()),'total_components':len(components),'components_G1A':field.n_structures,'components_G1B':ContinuousGeometryField(components,native,grouping='consistent').n_structures,'fixed_pose_checks':checks,'source_sha256':sha(e['source_path']),'map_sha256':sha(e['map_path']),'native_sha256':sha(npth)}
  if ds=='T8' and fr==1011:
   reps=[]
   for arm in ('G1','G2','G1'):
    st=time.perf_counter();fit=Registration(field,src,seed,sR,arm).solve(60);reps.append({'arm':arm,'status':fit['status'],'converged':fit['converged'],'iterations':fit['iterations'],'pose_xyz':fit['pose_xyz'],'pose_qxyzw':fit['pose_qxyzw'],'elapsed_ms':(time.perf_counter()-st)*1000})
   dtrans=[];dyaw=[]
   for q in reps[0:1]:
    pass
   q1=Rotation.from_quat(reps[0]['pose_qxyzw']);q3=Rotation.from_quat(reps[2]['pose_qxyzw']);dtrans=np.asarray(reps[0]['pose_xyz'])-np.asarray(reps[2]['pose_xyz']);dyaw=(q1.inv()*q3).magnitude()
   rec['repeatability']={'runs':reps,'G1_repeat_translation_delta_m':float(np.linalg.norm(dtrans)),'G1_repeat_rotation_delta_rad':float(dyaw)}
  out.append(rec);print(ds,fr,'native parent',rec['native_parent_components'],'A/B structures',rec['components_G1A'],rec['components_G1B'],'fixed max A-G2',max(z['A_vs_G2_cost_max_abs'] for z in checks),flush=True)
 O=OUT/'equivalence_checks.json';O.write_text(json.dumps({'classification':'FIXED_POSE_EQUIVALENCE_DIAGNOSTIC','rows':out},indent=2,allow_nan=False)+'\n')
def field_L(source):return max(1e-6,float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1)))))
if __name__=='__main__':main()
