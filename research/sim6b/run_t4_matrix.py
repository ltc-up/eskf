#!/usr/bin/env python3
"""Replay identical anomaly streams with the SIM-6B innovation monitor enabled.

Candidate runs reuse the injected sources built by run_t1_matrix.py so the
observation stream, initialization and duration match the detector-off replays.
"""
import argparse
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIM6B = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-6B')
SRC = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
OVERLAY = SIM6B / 'install/eskf_localizer'
sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_t1_matrix import CASES


def replay(item):
    idx, (tag, action) = item
    run = SIM6B / 'replays' / f'cand_{action}_{tag}'
    if run.exists():
        return tag, True, 'exists'
    logdir = SIM6B / 'logs/t4'
    logdir.mkdir(parents=True, exist_ok=True)
    cfg = ROOT / f'research/sim6b/eskf_sim_monitor_{action}.yaml'
    duration = '200' if tag == 'normal_200s' else '100'
    source = SRC if tag == 'normal_200s' else SIM6B / 'inject' / tag
    env = os.environ.copy()
    # One DDS domain per replay: concurrent workers must not see each other's
    # players, or every sensor event is delivered twice.
    env['ROS_DOMAIN_ID'] = str(184 + idx)
    cmd = [sys.executable, str(ROOT / 'research/sim5b/run_fixed.py'),
           '--archive', str(SIM6B), '--overlay', str(OVERLAY),
           '--source', str(source), '--duration', duration,
           '--config', str(cfg), '--tag', f'cand_{action}_{tag}']
    with open(logdir / f'{action}_{tag}.log', 'w') as f:
        r = subprocess.run(cmd, env=env, stdout=f, stderr=subprocess.STDOUT)
    return tag, r.returncode == 0, f'rc={r.returncode}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--action', choices=['downweight', 'isolate'], required=True)
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--only', default=None)
    ap.add_argument('--normal', action='store_true', help='also replay the clean source')
    args = ap.parse_args()
    tags = [c[0] for c in CASES if args.only is None or args.only in c[0]]
    if args.only is None or 'normal' in (args.only or ''):
        if args.normal or args.only:
            tags = tags + ['normal_200s']
    items = [(i, (t, args.action)) for i, t in enumerate(tags)]
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        for tag, ok, info in ex.map(replay, items):
            print(f'[t4:{args.action}] {tag}: {"ok" if ok else "FAIL"} {info} '
                  f'({time.time()-t0:.0f}s)', flush=True)
            if not ok:
                raise SystemExit(1)


if __name__ == '__main__':
    main()
