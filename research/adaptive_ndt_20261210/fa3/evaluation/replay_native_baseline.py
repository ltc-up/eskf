#!/usr/bin/env python3
"""Re-run native NDT summary for seven frozen FA2 sentinels via FA3 build."""
import json, subprocess, sys, hashlib
from pathlib import Path
ARCHIVE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/native_replay')
BIN=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/build/native_ndt_probe')
def main():
    OUT.mkdir(parents=True,exist_ok=True)
    events=json.loads((ARCHIVE/'candidate_alignments.json').read_text())['events']; results=[]
    for e in events:
        ds=e['dataset'].lower(); frame=int(e['frame'])
        source=Path(f'/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native/native_{ds}_{frame}.json')
        old=json.loads(source.read_text()); out=OUT/f'native_{ds}_{frame}.json'
        seed=[str(x) for x in e['seed_xyz']+e['seed_qxyzw']]
        cmd=[str(BIN),old['map_path'],old['source_path'],str(out),*seed,str(frame),'summary']
        cp=subprocess.run(cmd,check=True,capture_output=True,text=True)
        new=json.loads(out.read_text())
        po=new['native_pose']; oldp=e['native_ndt']['pose']
        dt=sum((po['xyz'][k]-oldp['xyz'][k])**2 for k in range(3))**.5
        results.append({'dataset':e['dataset'],'frame':frame,'converged':new['converged'],'iterations':new['iterations'],'score':new['score'],'fitness':new['fitness'],'translation_difference_m':dt,'native_pose':po,'stderr':cp.stderr.strip(),'output_sha256':hashlib.sha256(out.read_bytes()).hexdigest()})
        print(e['dataset'],frame,'converged',new['converged'],'iterations',new['iterations'],'dxyz',dt,'score',new['score'],flush=True)
    report={'classification':'IN_PROGRESS','binary_sha256':hashlib.sha256(BIN.read_bytes()).hexdigest(),'events':results}
    (OUT/'native_replay.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':main()
