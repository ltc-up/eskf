#!/usr/bin/env python3
"""Run requested FA3/FA2 regression tests and archive parsed pytest summary."""
import json,re,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[4];ARC=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
def main():
 cmd=['python3','-m','pytest','-p','no:cacheprovider','research/adaptive_ndt_20261210/fa3/tests/test_fa3.py','research/adaptive_ndt_20261210/fa2/tests/test_native_surface_score.py','-q']
 cp=subprocess.run(cmd,cwd=ROOT,text=True,capture_output=True);out=cp.stdout+cp.stderr;m=re.search(r'(?:(\d+) passed)?(?:,?\s*(\d+) failed)?\s+in\s+([0-9.]+)s',out)
 if not m:raise RuntimeError('Could not parse pytest summary:\n'+out)
 result={'command':' '.join(cmd),'exit_code':cp.returncode,'passed':int(m.group(1) or 0),'failed':int(m.group(2) or 0),'elapsed_s':float(m.group(3)),'stdout_stderr':out}
 (ARC/'test_results.json').write_text(json.dumps(result,indent=2)+'\n')
 print(out,end='')
 if cp.returncode:raise SystemExit(cp.returncode)
if __name__=='__main__':main()
