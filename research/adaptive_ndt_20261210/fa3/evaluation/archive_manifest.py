#!/usr/bin/env python3
"""Bind FA3 frozen inputs, research source and produced archive with SHA-256."""
import hashlib,json,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[4]
ARC=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for block in iter(lambda:f.read(1<<20),b''):h.update(block)
 return h.hexdigest()
def main():
 source=sorted((ROOT/'research/adaptive_ndt_20261210/fa3').rglob('*'))
 source_hashes={str(p.relative_to(ROOT)):sha(p) for p in source if p.is_file() and '__pycache__' not in p.parts}
 cand=json.loads((ARC/'results/candidate_alignments.json').read_text())
 inputs={}
 for e in cand['events']:
  inputs[f"{e['dataset']}_{e['frame']}"]={'header_ns':e['header_ns'],'source_path':e['source_path'],'source_sha256':e['source_sha256'],'map_path':e['map_path'],'map_sha256':e['map_sha256'],'native_export_sha256':e['native_export_sha256'],'seed_xyz':e['seed_xyz'],'seed_qxyzw':e['seed_qxyzw'],'gt_contract':e['gt_contract']}
 proc=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,check=True,text=True,capture_output=True)
 manifest={'phase':'FA3','branch':'codex/fa3-ndt-surface','base_commit':'320d20df8d472e5cb1c0417896ff87f364845c4c','head_before_FA3_commit':proc.stdout.strip(),'output_root':str(ARC),'input_contract':'FA2 frozen 0.8m Source, ROI map, first-consumed Seed, same-Header full-pose GT; NDT resolution 1.5m DIRECT7','inputs':inputs,'native_binary_sha256':sha(ARC/'build/native_ndt_probe'),'source_sha256':source_hashes,'result_sha256':{str(p.relative_to(ARC)):sha(p) for p in sorted((ARC/'results').rglob('*')) if p.is_file()},'test_results':json.loads((ARC/'test_results.json').read_text()),'production_changes':False,'excluded': ['large input PCD/MCAP files are referenced by hash, not copied','no production ESKF, default config, map, or bag modification']}
 (ARC/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
 paths=[p for p in sorted(ARC.rglob('*')) if p.is_file() and p.name!='SHA256SUMS']
 (ARC/'SHA256SUMS').write_text(''.join(f'{sha(p)}  {p.relative_to(ARC)}\n' for p in paths))
 print(f'wrote manifest for {len(inputs)} frozen frames and {len(paths)} archive files')
if __name__=='__main__':main()
