#!/usr/bin/env python3
"""Hash FA6 source and external artifacts and write the archive manifest."""
import hashlib,json,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[4]
FA6=ROOT/'research/adaptive_ndt_20261210/fa6'
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15')
BASE='5c273e11eaa972d4415a3113ff27f14630973264'
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def main():
 files=sorted(p for p in ARCH.rglob('*') if p.is_file() and p.name not in ('SHA256SUMS','manifest.json'))
 inventory={str(p.relative_to(ARCH)):sha(p) for p in files}
 sources=[p for base in (FA6,ROOT/'research/adaptive_ndt_20261210/fa5/geometry/continuous_field.py',ROOT/'research/adaptive_ndt_20261210/fa5/tests/test_continuous_field.py')
          for p in ([base] if base.is_file() else base.rglob('*')) if p.is_file() and '__pycache__' not in p.parts]
 source_inventory={str(p.relative_to(ROOT)):sha(p) for p in sorted(sources)}
 manifest={'phase':'FA6','date':'2026-12-15','base_commit':BASE,
  'branch':'codex/fa6-geometric-field-validation','classification':'MECHANISM_DIAGNOSTIC_EXPANSION',
  'commands':[
   'python3 -m unittest research.adaptive_ndt_20261210.fa5.tests.test_continuous_field research.adaptive_ndt_20261210.fa6.tests.test_qualification -v',
   'python3 -m research.adaptive_ndt_20261210.fa6.evaluation.run_bridge_synthetic',
   'python3 -m research.adaptive_ndt_20261210.fa6.evaluation.audit_real_bridge',
   'python3 research/adaptive_ndt_20261210/fa6/evaluation/run_e1_diagnostic.py',
   'python3 research/adaptive_ndt_20261210/fa6/evaluation/run_p0_icp.py',
   'python3 research/adaptive_ndt_20261210/fa6/evaluation/run_map_group_2x2.py',
   'python3 research/adaptive_ndt_20261210/fa6/evaluation/finalize_fa6.py'],
  'status_contract':['NUMERICAL_CONVERGENCE','GEOMETRIC_QUALIFICATION','ENGINEERING_QUALIFICATION','DIAGNOSTIC_EXPANSION','CANDIDATE_PROMOTION'],
  'production_changes':False,'cuda':'NOT_RUN','eskf_integration':'NOT_RUN','T8_full_89':'NOT_RUN',
  'source_sha256':source_inventory,'archive_sha256':inventory}
 (ARCH/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
 files=sorted(p for p in ARCH.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
 (ARCH/'SHA256SUMS').write_text(''.join(f'{sha(p)}  {p.relative_to(ARCH)}\n' for p in files))
 print(f'hash sealed {len(source_inventory)} source files and {len(files)} archive artifacts')
if __name__=='__main__':main()
