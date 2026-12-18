#!/usr/bin/env python3
"""Run the pre-registered G0/G1/G2/G3 seven-frame frozen comparison."""
import csv
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),
              str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration

FA3=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
FA2=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results')


def sha(p):
    h=hashlib.sha256()
    with open(p,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()


def main():
    archived=json.loads((FA3/'results/candidate_alignments.json').read_text())
    rows=[]
    full=[]
    for event in archived['events']:
        ds,frame=event['dataset'],int(event['frame'])
        native_path=FA2/f'native/native_{ds.lower()}_{frame}.json'
        native=json.loads(native_path.read_text())
        source=pcd.read_pcd_xyz(event['source_path'])
        target=pcd.read_pcd_xyz(event['map_path'])
        t0=time.perf_counter()
        components,stats=build_components(target)
        component_ms=(time.perf_counter()-t0)*1000
        base=ContinuousGeometryField(components,native)
        sparse=ContinuousGeometryField(components,native,target,add_lines=True)
        gt_t,gt_R,gt_contract=gt_pose(ds,frame,int(event['header_ns']))
        seed_t=np.asarray(event['seed_xyz'],float)
        seed_R=Rotation.from_quat(event['seed_qxyzw']).as_matrix()
        ref=event['native_ndt']
        rows.append({'dataset':ds,'frame':frame,'method':'N0','status':'native_converged' if ref['converged'] else 'native_not_converged',
          'converged':ref['converged'],'lateral_m':ref['gt_error']['lateral_m'],
          'longitudinal_m':ref['gt_error']['longitudinal_m'],'xy_m':ref['gt_error']['xy_m'],
          'yaw_deg':ref['gt_error']['yaw_deg'],'elapsed_ms':None,'support_fraction':None,'gradient_inf':None})
        fits={}
        for arm in ('G0','G1','G2','G3'):
            field=sparse if arm=='G3' else base
            reg=Registration(field,source,seed_t,seed_R,arm)
            fit=reg.solve()
            fit['gt_error']=errors(np.asarray(fit['pose_xyz']),Rotation.from_quat(fit['pose_qxyzw']).as_matrix(),gt_t,gt_R)
            fit['field_precompute_ms']=field.precompute_ms
            fit['component_precompute_ms']=component_ms
            fit['field_storage_bytes']=field.storage_bytes
            fits[arm]=fit
            er=fit['gt_error']
            rows.append({'dataset':ds,'frame':frame,'method':arm,'status':fit['status'],'converged':fit['converged'],
              'lateral_m':er['lateral_m'],'longitudinal_m':er['longitudinal_m'],'xy_m':er['xy_m'],
              'yaw_deg':er['yaw_deg'],'elapsed_ms':fit['elapsed_ms'],
              'support_fraction':fit['supported']/len(source),'gradient_inf':fit['projected_gradient_inf']})
            print(ds,frame,arm,fit['status'],'iter',fit['iterations'],'cost',round(fit['cost'],5),
                  'lat_cm',round(100*abs(er['lateral_m']),2),flush=True)
        full.append({'dataset':ds,'frame':frame,'event_id':event['event_id'],'header_ns':event['header_ns'],
          'source_path':event['source_path'],'map_path':event['map_path'],
          'source_sha256':sha(event['source_path']),'map_sha256':sha(event['map_path']),
          'native_export_sha256':sha(native_path),'source_n':len(source),'map_n':len(target),
          'components':len(components),'component_stats':stats,'line_components':int(np.count_nonzero(sparse.kinds==1)),
          'gt_contract':gt_contract,'N0':ref,'fits':fits})
        (OUT/'candidate_alignments_partial.json').write_text(json.dumps({'events':full},indent=2,allow_nan=False)+'\n')
    with (OUT/'candidate_alignments.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (OUT/'candidate_alignments.json').write_text(json.dumps({'classification':'MECHANISM_SCREENING',
        'preregistered_arms':['N0','G0','G1','G2','G3'],
        'source_fa3_manifest_sha256':sha(FA3/'results/candidate_alignments.json'),
        'events':full},indent=2,allow_nan=False)+'\n')
    print('wrote',OUT/'candidate_alignments.json')


if __name__=='__main__':main()
