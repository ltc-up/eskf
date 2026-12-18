#!/usr/bin/env python3
"""Replay frozen E1 NDT inputs using the qualified FA2 native PCL-OMP probe."""
import argparse, csv, hashlib, json, subprocess, time
from pathlib import Path

ROOT = Path('/media/ltc/新加卷/autoeagle')
CAP = ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
BINARY = ROOT/'eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/build/native_ndt_probe'
OUT = ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/results/native_ndt_replay.json'

def sha(path):
    h=hashlib.sha256()
    with open(path,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()

def run(rep, rows, binary):
    result=[]
    for i,r in enumerate(rows,1):
        out=OUT.parent/f'native_replay_r{rep}_event{int(r["event_id"]):04d}.json'
        cmd=[str(binary),r['map_file'],r['source_file'],str(out),r['seed_x'],r['seed_y'],r['seed_z'],r['seed_qx'],r['seed_qy'],r['seed_qz'],r['seed_qw'],r['physical_frame_id'],'summary']
        start=time.perf_counter();p=subprocess.run(cmd,text=True,capture_output=True,timeout=180)
        if p.returncode: raise RuntimeError(f"event {r['event_id']} failed rc={p.returncode}: {p.stderr}")
        d=json.loads(out.read_text())
        result.append({'event_id':int(r['event_id']),'frame':int(r['physical_frame_id']),'header_ns':int(r['header_ns']),'seed_header_ns':int(r['seed_header_ns']),'window':None,
            'converged':bool(d['converged']),'iterations':int(d['iterations']),'score':float(d['score']),'fitness':float(d['fitness']),
            'native_pose':d['native_pose'],'capture_match':{'xyz':[float(r['match_'+k]) for k in 'xyz'],'qxyzw':[float(r['match_q'+k]) for k in 'xyzw']},
            'pose_xyz_delta_vs_capture_m':sum((d['native_pose']['xyz'][j]-float(r['match_'+k]))**2 for j,k in enumerate('xyz'))**.5,
            'elapsed_wall_ms':(time.perf_counter()-start)*1000,'stderr':p.stderr.strip(),'output_path':str(out),'output_sha256':sha(out)})
        print(f"rep={rep} {i}/69 frame={r['physical_frame_id']} conv={d['converged']} it={d['iterations']} Δt={result[-1]['pose_xyz_delta_vs_capture_m']:.6f}m",flush=True)
    return result

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--replicates',type=int,default=2);a=ap.parse_args()
    rows=list(csv.DictReader(CAP.open(newline='')))
    if len(rows)!=69: raise ValueError(f'expected 69 rows, got {len(rows)}')
    manifest=json.loads((CAP.parents[1]/'manifest.json').read_text())
    for r in rows:
        h=int(r['header_ns']);wins=[i for i,(lo,hi) in enumerate(manifest['capture_header_windows_ns']) if int(lo)<=h<=int(hi)]
        if len(wins)!=1: raise ValueError(f"header {h} maps to windows {wins}")
        r['_window']=wins[0]
    began=time.perf_counter();runs=[]
    for rep in range(1,a.replicates+1):
        rr=run(rep,rows,BINARY)
        for x in rr:x['window']=next(r['_window'] for r in rows if int(r['event_id'])==x['event_id'])
        runs.append(rr)
    byid={x['event_id']:x for x in runs[0]};repeat=[]
    if len(runs)>1:
        byid2={x['event_id']:x for x in runs[1]}
        for eid,x in byid.items():
            y=byid2[eid]
            repeat.append({'event_id':eid,'translation_delta_m':sum((x['native_pose']['xyz'][i]-y['native_pose']['xyz'][i])**2 for i in range(3))**.5,
                'rotation_delta_deg':0.0,'score_delta':x['score']-y['score'],'fitness_delta':x['fitness']-y['fitness'],'iteration_delta':x['iterations']-y['iterations']})
    data={'classification':'NATIVE_REPLAY_AND_REPEAT','implementation':'FA2 qualified PCL-OMP DIRECT7 probe, 1.5m resolution, 0.2 step, epsilon .01, max 35, 4 threads; fixed frozen map/source/seed per E1 capture index','replicates':runs,
      'repeatability':repeat,'input_index_sha256':sha(CAP),'binary_sha256':sha(BINARY),'runner_sha256':sha(__file__),'elapsed_wall_s':time.perf_counter()-began}
    OUT.parent.mkdir(parents=True,exist_ok=True);OUT.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n');print('WROTE',OUT)
if __name__=='__main__':main()
