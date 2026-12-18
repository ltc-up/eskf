#!/usr/bin/env python3
"""Offline P0 audit of FA3 H2's support guard on frozen poses/trajectories."""
import csv, hashlib, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT/'research/adaptive_ndt_20261210/fa1'),
                str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components, OFF7
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose
from research.adaptive_ndt_20261210.fa3.optimization.candidates import H2Objective

BASE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
ARCH = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/results')

def sha(path):
    h=hashlib.sha256()
    with open(path,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()

def interpolate_pose(st, sR, et, eR, a):
    rel=Rotation.from_matrix(eR@sR.T).as_rotvec()
    return st+a*(et-st), Rotation.from_rotvec(a*rel).as_matrix()@sR

def pose_rows(obj, t, R, label):
    z=np.r_[t-obj.seed_t, obj.L*Rotation.from_matrix(R@obj.seed_R.T).as_rotvec()]
    frozen=obj.freeze(z); raw=float(frozen(z)[0]); inf=frozen.info
    return {'label':label,'z':z,'raw_cost':raw,'info':inf,
            'outlier_cost_finite':float(frozen.outlier_sum),
            'hard_guard_cost':'Infinity' if inf['seed_eligible_lost'] else raw}

def support_only(obj, t, R):
    z=np.r_[t-obj.seed_t, obj.L*Rotation.from_matrix(R@obj.seed_R.T).as_rotvec()]
    x,_=__import__('research.adaptive_ndt_20261210.fa3.optimization.candidates',fromlist=['_pose'])._pose(
        obj.source,obj.seed_t,obj.seed_R,z,obj.L)
    base=np.floor(x/obj.resolution).astype(np.int32)
    ids=np.full((len(x),7),-1,dtype=np.int32)
    for k,off in enumerate(OFF7):
        keys=base+off
        ids[:,k]=[obj.key_to_cell.get(tuple(row),-1) for row in keys]
    covered=np.any(ids>=0,axis=1)
    return {'covered_source_points':int(covered.sum()),'direct7_pairs':int(np.count_nonzero(ids>=0)),
            'seed_eligible_lost':int(np.count_nonzero(obj.seed_eligible & ~covered))}

def main():
    doc=json.loads((BASE/'results/candidate_alignments.json').read_text())
    old_inputs=json.loads((ARCH/'candidate_alignments.json').read_text())
    old={(e['dataset'],int(e['frame'])):e for e in old_inputs['events']}
    points=[]; summaries=[]
    for e in doc['events']:
        ds,frame=e['dataset'],int(e['frame']);native_path=ARCH/f'native/native_{ds.lower()}_{frame}.json';native=json.loads(native_path.read_text())
        source=ioimpl.read_pcd_xyz(native['source_path']);target=ioimpl.read_pcd_xyz(native['map_path']);
        comps,_=build_components(target)
        st=np.asarray(e['seed_xyz'],float);sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix()
        nt=np.asarray(e['native_ndt']['pose']['xyz'],float);nR=Rotation.from_quat(e['native_ndt']['pose']['qxyzw']).as_matrix()
        gt,gR,gtmeta=gt_pose(ds,frame,int(e['header_ns']))
        h2old=e['H2']
        pt=np.asarray(h2old['pose_xyz'],float);pR=Rotation.from_quat(h2old['pose_qxyzw']).as_matrix()
        obj=H2Objective(native,comps,source,st,sR)
        poses=[pose_rows(obj,st,sR,'seed'),pose_rows(obj,nt,nR,'native_ndt'),
               pose_rows(obj,gt,gR,'same_header_gt'),pose_rows(obj,pt,pR,'fa3_h2_proposal')]
        for path_name,end_t,end_R in [('seed_to_native',nt,nR),('seed_to_gt',gt,gR)]:
            for k in range(101):
                a=k/100;tt,RR=interpolate_pose(st,sR,end_t,end_R,a)
                poses.append(pose_rows(obj,tt,RR,f'{path_name}:{a:.2f}'))
        seed_support=None
        for row in poses:
            inf=row['info']; n=int(inf['covered_source_points']); eligible=int(np.count_nonzero(obj.seed_eligible))
            if row['label']=='seed':seed_support=n
            pr={'dataset':ds,'frame':frame,'label':row['label'],'cost_without_guard':row['raw_cost'],
                'cost_with_fa3_guard':row['hard_guard_cost'],'covered_points':n,'seed_eligible_points':eligible,
                'seed_eligible_lost':int(inf['seed_eligible_lost']),'direct7_pairs':int(inf['native_pairs']),
                'plane_terms':int(inf['plane_terms']),'finite_outlier_cost':row['outlier_cost_finite'],
                'support_change_from_seed':n-seed_support if seed_support is not None else 0,
                'association_signature':inf['association_signature']}
            points.append(pr)
        for path_name,end_t,end_R in [('seed_to_native',nt,nR),('seed_to_gt',gt,gR)]:
            path=[]
            # Dense support-only scan is vectorized by point/candidate key. The
            # expensive complete geometric objective is evaluated at endpoints.
            for k in range(101):
                a=k/100;tt,RR=interpolate_pose(st,sR,end_t,end_R,a)
                si=support_only(obj,tt,RR)
                path.append({'fraction':a,**si})
                points.append({'dataset':ds,'frame':frame,'label':f'{path_name}:{a:.2f}',
                    'cost_without_guard':None,'cost_with_fa3_guard':None,'covered_points':si['covered_source_points'],
                    'seed_eligible_points':int(np.count_nonzero(obj.seed_eligible)),
                    'seed_eligible_lost':si['seed_eligible_lost'],'direct7_pairs':si['direct7_pairs'],
                    'plane_terms':None,'finite_outlier_cost':None,
                    'support_change_from_seed':si['covered_source_points']-seed_support,
                    'association_signature':None})
            lost=next((x for x in path if x['seed_eligible_lost']>0),None)
            summaries.append({'dataset':ds,'frame':frame,'path':path_name,
                'first_fraction_with_any_eligible_loss':None if lost is None else lost['fraction'],
                'first_lost_count':None if lost is None else lost['seed_eligible_lost'],
                'start_eligible':int(np.count_nonzero(obj.seed_eligible)),
                'end_lost_count':path[-1]['seed_eligible_lost'],
                'end_support_delta':int(path[-1]['covered_source_points']-path[0]['covered_source_points']),
                'start_finite_cost':poses[0]['raw_cost'],'end_finite_cost':poses[1 if path_name=='seed_to_native' else 2]['raw_cost'],
                'start_guard_cost':poses[0]['hard_guard_cost'],
                'end_guard_cost':poses[1 if path_name=='seed_to_native' else 2]['hard_guard_cost']})
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'p0_pose_support.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(points[0]));w.writeheader();w.writerows(points)
    result={'source_results_sha256':sha(BASE/'results/candidate_alignments.json'),
            'historical_inputs_sha256':sha(ARCH/'candidate_alignments.json'),
            'classification':'VALID_DIAGNOSTIC','pose_rows':len(points),'paths':summaries}
    (OUT/'p0_support_diagnostic.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
