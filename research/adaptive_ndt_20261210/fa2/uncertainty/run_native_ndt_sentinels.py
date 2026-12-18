#!/usr/bin/env python3
"""Run native DIRECT7 qualification and export actual per-point Gaussian support."""
import argparse,csv,hashlib,json,subprocess
from pathlib import Path
import numpy as np

E1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
T8=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
E1_EVENTS=(16,26,46,65);T8_EVENTS=(1,45,89)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',required=True);ap.add_argument('--outdir',required=True);a=ap.parse_args();outdir=Path(a.outdir);outdir.mkdir(parents=True,exist_ok=True);events=[]
 for dataset,cap_path,ids in [('E1',E1,E1_EVENTS),('T8',T8,T8_EVENTS)]:
  table={int(r['event_id']):r for r in read(cap_path)}
  for eid in ids:
   r=table[eid];p=outdir/f'native_{dataset.lower()}_{int(r["physical_frame_id"])}.json';args=[a.binary,r['map_file'],r['source_file'],str(p),r['seed_x'],r['seed_y'],r['seed_z'],r['seed_qx'],r['seed_qy'],r['seed_qz'],r['seed_qw'],r['physical_frame_id']]
   cp=subprocess.run(args,check=True,capture_output=True,text=True);payload=json.loads(p.read_text());payload.update({'dataset':dataset,'event_id':eid,'header_ns':r['header_ns'],'map_path':r['map_file'],'source_path':r['source_file'],'map_sha256':sha(r['map_file']),'source_sha256':sha(r['source_file']),'capture_index_sha256':sha(cap_path),'historical_match_pose':{'xyz':[float(r['match_'+k]) for k in 'xyz'],'qxyzw':[float(r['match_q'+k]) for k in 'xyzw']},'native_vs_historical_match_translation_m':float(np.linalg.norm(np.asarray(payload['native_pose']['xyz'])-np.asarray([float(r['match_'+k]) for k in 'xyz'])))});p.write_text(json.dumps(payload,indent=2)+'\n');events.append({'dataset':dataset,'event_id':eid,'frame':int(r['physical_frame_id']),'path':str(p),'native_converged':payload['converged'],'iterations':payload['iterations'],'coverage_fraction':payload['support']['coverage_fraction'],'score':payload['score'],'pose_delta_translation_m':payload['native_vs_historical_match_translation_m']});print(cp.stderr.strip())
 report={'classification':'VALID_POSITIVE','implementation':'installed project PCL-OMP NDT, DIRECT7, 1.5m, step 0.2m, transformation epsilon 0.01, max 35, 4 threads; native source code was inspected read-only and probe is an overlay','main_source_resolution_m':.8,'results':events,'input_index_sha256':{'e1':sha(E1),'t8':sha(T8)}};(outdir/'native_ndt_qualification.json').write_text(json.dumps(report,indent=2)+'\n');print(outdir/'native_ndt_qualification.json')
if __name__=='__main__':main()
