#!/usr/bin/env python3
"""Validate native NDT score equivalence and objective gradients at frozen sentinels."""
import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1')]
from research.adaptive_ndt_20261210.fa7.evaluation import same_pose_objective_analysis as a
BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
def main():
 cap={int(x['physical_frame_id']):x for x in a.rows(a.CAP)};gt={int(x['header_ns']):x for x in a.rows(a.GT)};pri=json.load(open(a.PRIOR));pri={int(x['header_ns']):x for x in pri['rows']};udfj=json.load(open(a.UDF));udf={int(x['frame']):x for x in udfj['results']};udf_fields={x['map_sha256']:x for x in udfj['fields']};native=json.load(open(a.NATIVE_MAN));nby={x['map_sha256']:json.load(open(x['export_path'])) for x in native['maps']}
 score=[];grad=[]
 for frame in sorted([470,474,479,838,843,847,1165,1170,1174,1906,1911,1915]):
  c=cap[frame];h=int(c['header_ns']);s=a.pcd.read_pcd_xyz(c['source_file']);t=a.pcd.read_pcd_xyz(c['map_file']);msha=a.sha(c['map_file']);nd=nby[msha];nf=a.NDTField(nd,s);comp,stats=a.build_components(t);gf=a.ContinuousGeometryField(comp,grouping='consistent');uf=a.UDFField(udf_fields[msha]);tree=a.cKDTree(t)
  np0=nd['native_pose'];native_pose=a.pose(np0['xyz'],np0['qxyzw']);native_source=a.pcd.read_pcd_xyz(cap[int(nd['frame'])]['source_file']);nf_native=a.NDTField(nd,native_source)
  z=nf_native.evaluate(native_pose,native_source);reported=float(nd['score']);pred=-z['value']*len(native_source)
  score.append({'frame':frame,'source_points':len(s),'reported_native_score':reported,'recomputed_native_score':pred,'abs_difference':abs(reported-pred),'relative_difference':abs(reported-pred)/max(abs(reported),1e-12),'native_converged':nd['converged']})
  poses={'ndt_match':(np.array([float(c['match_'+k]) for k in 'xyz']),Rotation.from_quat([float(c['match_q'+k]) for k in 'xyzw'])),'gt':(np.array([float(gt[h]['gt_'+k]) for k in 'xyz']),Rotation.from_quat([float(gt[h]['gt_q'+k]) for k in 'xyzw']))}
  funcs={'NDT':lambda pp:nf.evaluate(pp,s),'UDF':lambda pp:uf.evaluate(pp,s,tree),'G1B':lambda pp:a.g1_eval(gf,pp,s)};radius=float(np.sqrt(np.mean(np.sum((s-s.mean(0))**2,axis=1))))
  for pn,pp in poses.items():
   for method,fn in funcs.items():
    z=fn(pp);g=z['gradient'];err=[]
    for k in range(6):
     eps=2e-5 if k<3 else 2e-5/max(radius,1e-6);v=np.zeros(6);v[k]=eps
     fp=fn(a.apply_right(pp,v))['value'];fm=fn(a.apply_right(pp,-v))['value'];fd=(fp-fm)/(2*eps);err.append(abs(fd-g[k])/max(1.,abs(fd),abs(g[k])))
    grad.append({'frame':frame,'pose':pn,'method':method,'max_scaled_central_difference_error':max(err),'axis_errors':err,'gradient_decomposition_error':z.get('gradient_decomposition_sum_error')})
 out={'native_score_reproduction':score,'gradient_checks':grad,'limits':{'native_score_relative_error_target':1e-5,'gradient_scaled_error_target':1e-5,'gradient_note':'finite differences are local smooth-neighborhood checks; DIRECT7 and surface structure/support transitions are separately reported by same-pose analysis'}}
 (ARCH/'objective_profiles/math_validation.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
 print('NDT score max relative error',max(x['relative_difference'] for x in score));print('gradient max normalized error by method',{m:max(x['max_scaled_central_difference_error'] for x in grad if x['method']==m) for m in funcs})
if __name__=='__main__':main()
