#!/usr/bin/env python3
"""Export native DIRECT7 Gaussian maps once per frozen ROI used by FA7 P2."""
import csv, hashlib, json, subprocess
from pathlib import Path

ROOT=Path('/media/ltc/新加卷/autoeagle')
ARCH=ROOT/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
CAP=ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
FRAMES=set(range(470,480))|set(range(838,848))|set(range(1165,1175))|set(range(1906,1916))
BIN=ARCH/'build/native_ndt_probe_fa7'; OUT=ARCH/'native_exports'; OUT.mkdir(parents=True,exist_ok=True)
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 rows=list(csv.DictReader(open(CAP))); selected=[r for r in rows if int(r['physical_frame_id']) in FRAMES]
 if len(selected)!=40:raise ValueError(f'expected 40 frozen frames, got {len(selected)}')
 unique={}
 for r in selected:unique.setdefault(sha(r['map_file']),r)
 manifest=[]
 for h,r in sorted(unique.items()):
  dest=OUT/f'{h}.json'
  args=[str(BIN),r['map_file'],r['source_file'],str(dest),r['seed_x'],r['seed_y'],r['seed_z'],r['seed_qx'],r['seed_qy'],r['seed_qz'],r['seed_qw'],r['physical_frame_id']]
  p=subprocess.run(args,capture_output=True,text=True,check=True)
  print(p.stderr.strip(),flush=True)
  j=json.loads(dest.read_text());
  if len(j['gaussian_cells'])==0:raise ValueError(f'no exported cells in {dest}')
  manifest.append({'map_sha256':h,'map_path':r['map_file'],'source_frame':int(r['physical_frame_id']),'export_path':str(dest),'export_sha256':sha(dest),'gaussian_cells':len(j['gaussian_cells']),'native_converged':j['converged'],'native_support_fraction':j['support']['coverage_fraction'],'native_score':j['score']})
 (OUT/'manifest.json').write_text(json.dumps({'frames':40,'unique_roi_maps':len(manifest),'maps':manifest},indent=2)+'\n')
 print('exported maps',len(manifest),'coverage frame count',len(selected))
if __name__=='__main__':main()
