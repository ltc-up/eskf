#!/usr/bin/env python3
"""Run N2/H1-T/H2 on the exact seven FA2 frozen inputs and write full traces."""
import argparse, csv, hashlib, json, sys, time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'research/adaptive_ndt_20261210/fa1'))
sys.path.insert(0, str(ROOT / 'research/adaptive_ndt_20261210/fa2'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose, errors
from research.adaptive_ndt_20261210.fa3.optimization.candidates import H1Objective, H2Objective, _pose
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import LMSettings

ARCHIVE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
EVENTS = ARCHIVE / 'candidate_alignments.json'
OUT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')

def sha(path):
    h=hashlib.sha256()
    with open(path,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--output',default=str(OUT/'results/candidate_alignments.json')); a=ap.parse_args()
    raw=json.loads(EVENTS.read_text()); results=[]
    settings=LMSettings(max_iterations=60, max_rejections=12,
                        initial_radius_m=.25, max_radius_m=2.,
                        initial_damping=1e-3, accept_ratio=.1,
                        gradient_tol=1e-5, step_tol_m=1e-6,
                        relative_cost_tol=1e-9)
    for e in raw['events']:
        ds=e['dataset'].lower(); frame=int(e['frame'])
        native_path=ARCHIVE/'native'/f'native_{ds}_{frame}.json'
        native=json.loads(native_path.read_text())
        source_path=Path(native['source_path']); map_path=Path(native['map_path'])
        source=ioimpl.read_pcd_xyz(source_path); target=ioimpl.read_pcd_xyz(map_path)
        sp=np.asarray(e['seed_xyz'],float); sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix()
        t0=time.perf_counter(); comps, component_stats=build_components(target); build_ms=(time.perf_counter()-t0)*1000
        gp,gR,gtmeta=gt_pose(e['dataset'],frame,int(e['header_ns']))
        fits={}
        h1n=H1Objective(native,comps,source,sp,sR,geometric=False)
        h1g=H1Objective(native,comps,source,sp,sR,geometric=True)
        for name,obj in [('N2',h1n),('H1-T',h1g)]:
            t=time.perf_counter(); fit=obj.solve(settings); elapsed=(time.perf_counter()-t)*1000
            z=np.asarray(fit['z_scaled_m']); pR=Rotation.from_rotvec(z[3:]/obj.L).as_matrix()@sR; pt=sp+z[:3]
            fit.update({'elapsed_ms':elapsed,'pose_xyz':pt.tolist(),'pose_qxyzw':Rotation.from_matrix(pR).as_quat().tolist(),
                        'gt_error':errors(pt,pR,gp,gR),'objective':name})
            fits[name]=fit
        h2=H2Objective(native,comps,source,sp,sR)
        t=time.perf_counter(); f2=h2.solve(settings); elapsed=(time.perf_counter()-t)*1000
        z=np.asarray(f2['z_scaled_m']); pR=Rotation.from_rotvec(z[3:]/h2.L).as_matrix()@sR; pt=sp+z[:3]
        f2.update({'elapsed_ms':elapsed,'pose_xyz':pt.tolist(),'pose_qxyzw':Rotation.from_matrix(pR).as_quat().tolist(),
                    'gt_error':errors(pt,pR,gp,gR),'objective':'H2'})
        results.append({'dataset':e['dataset'],'frame':frame,'event_id':e['event_id'],'header_ns':int(e['header_ns']),
                        'source_path':str(source_path),'map_path':str(map_path),'source_sha256':sha(source_path),'map_sha256':sha(map_path),
                        'native_export_sha256':sha(native_path),'source_n':len(source),'map_n':len(target),
                        'component_count':len(comps),'component_stats':component_stats,'component_build_ms':build_ms,
                        'seed_xyz':sp.tolist(),'seed_qxyzw':list(e['seed_qxyzw']),'gt_contract':gtmeta,
                        'native_ndt':e['native_ndt'],'historical_N1':e['fits']['N1'],'historical_H1_LBFGSB':e['fits']['H1'],
                        'fits':fits,'H2':f2})
        print(e['dataset'],frame,*(f'{n}={fits[n]["status"]}' for n in fits),f'H2={f2["status"]}',flush=True)
    doc={'classification':'IN_PROGRESS','source_manifest_sha256':sha(EVENTS),'solver_settings':settings.__dict__,'events':results}
    path=Path(a.output);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(doc,indent=2)+'\n')
    flat=[]
    for e in results:
        for name,fit in [('N0',e['native_ndt']),('N1-LBFGSB',e['historical_N1']),('H1-LBFGSB',e['historical_H1_LBFGSB']),('N2',e['fits']['N2']),('H1-T',e['fits']['H1-T']),('H2',e['H2'])]:
            err=fit.get('gt_error',{})
            flat.append({'dataset':e['dataset'],'frame':e['frame'],'method':name,'converged':fit.get('converged',fit.get('success')),
                         'status':fit.get('status',fit.get('message')),'iterations':fit.get('iterations',fit.get('outer_iterations')),
                         'gradient_norm':fit.get('projected_gradient_inf',fit.get('gradient_norm_scaled')),
                         'lateral_m':err.get('lateral_m'),'longitudinal_m':err.get('longitudinal_m'),'xy_m':err.get('xy_m'),
                         'yaw_deg':err.get('yaw_deg'),'elapsed_ms':fit.get('elapsed_ms')})
    with (path.parent/'candidate_alignments.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    print('wrote',path)

if __name__=='__main__': main()
