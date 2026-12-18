#!/usr/bin/env python3
"""Build and replay the SIM-6B T1 anomaly matrix (baseline detector off)."""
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
OVERLAY = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B/install/eskf_localizer')

# Window anchors (seconds relative to the first LiDAR Header):
#   static   GT 20-30 s  -> rel 13.6-23.6
#   bend     GT 50-55 s  -> rel 43.6-48.6
#   straight GT 75-90 s  -> rel 68.6-83.6
CASES = [
    # tag, mode, start, end, extra args
    ('single_lat_p025_bend', 'single', 44.0, 0, ['--dy', '0.25']),
    ('single_lat_n025_straight', 'single', 74.0, 0, ['--dy', '-0.25']),
    ('single_lon_p050_straight', 'single', 74.0, 0, ['--dx', '0.5']),
    ('single_lon_n050_bend', 'single', 44.0, 0, ['--dx', '-0.5']),
    ('single_lon_p3_straight', 'single', 74.0, 0, ['--dx', '3.0']),
    ('step_lat_p015_straight', 'step', 74.0, 84.0, ['--dy', '0.15']),
    ('step_lat_n015_straight', 'step', 74.0, 84.0, ['--dy', '-0.15']),
    ('step_lon_p015_straight', 'step', 74.0, 84.0, ['--dx', '0.15']),
    ('step_lon_n015_bend', 'step', 44.0, 54.0, ['--dx', '-0.15']),
    ('step_lat_p075_straight', 'step', 74.0, 84.0, ['--dy', '0.75']),
    ('drift_lat_p10_straight', 'drift', 74.0, 84.0, ['--dy', '1.0', '--drift-seconds', '10']),
    ('drift_lon_p10_bend', 'drift', 44.0, 54.0, ['--dx', '1.0', '--drift-seconds', '10']),
    ('yaw_p2_bend', 'yaw', 44.0, 54.0, ['--dyaw-deg', '2']),
    ('yaw_n2_straight', 'yaw', 74.0, 84.0, ['--dyaw-deg', '-2']),
    ('rollpitch_2_straight', 'rollpitch', 74.0, 84.0, ['--roll-deg', '2', '--pitch-deg', '2']),
    ('roll_5_straight', 'rollpitch', 74.0, 84.0, ['--roll-deg', '5']),
    ('yaw_large_10_straight', 'yaw', 74.0, 84.0, ['--dyaw-deg', '10']),
    ('drop_bend_05', 'drop', 44.0, 44.5, []),
    ('drop_bend_1', 'drop', 44.0, 45.0, []),
    ('drop_bend_2', 'drop', 44.0, 46.0, []),
    ('drop_bend_5', 'drop', 44.0, 49.0, []),
    ('drop_straight_05', 'drop', 78.0, 78.5, []),
    ('drop_straight_2', 'drop', 78.0, 80.0, []),
    ('drop_straight_5', 'drop', 78.0, 83.0, []),
    ('drop_static_2', 'drop', 18.0, 20.0, []),
    ('drop_static_5', 'drop', 18.0, 23.0, []),
    ('kistler_invalid_bend5', 'kistler_invalid', 44.0, 49.0, []),
    ('kistler_drop_bend5', 'kistler_drop', 44.0, 49.0, []),
    ('kistler_wrong_x3_straight', 'kistler_wrong', 74.0, 84.0,
     ['--kistler-dvx', '3.0']),
    ('kistler_wrong_y3_straight', 'kistler_wrong', 74.0, 84.0,
     ['--kistler-dvy', '3.0']),
]


def inject(case):
    tag, mode, start, end, extra = case
    out = SIM6B / 'inject' / tag
    if out.exists():
        return tag, True, 'exists'
    cmd = [sys.executable, str(ROOT / 'research/sim6b/inject_mcap.py'),
           '--source', str(SRC), '--out', str(out), '--mode', mode,
           '--start-s', str(start), '--end-s', str(end)] + extra
    r = subprocess.run(cmd, capture_output=True, text=True)
    return tag, r.returncode == 0, (r.stdout + r.stderr).strip()[-2000:]


def replay(item):
    idx, (tag, mode, start, end, extra) = item
    run = SIM6B / 'replays' / f'replay_{tag}'
    if run.exists():
        return tag, True, 'exists'
    logdir = SIM6B / 'logs/t1'
    logdir.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    # Separate DDS domains so parallel replays cannot see each other.
    env['ROS_DOMAIN_ID'] = str(174 + idx % 3)
    cmd = [sys.executable, str(ROOT / 'research/sim5b/run_fixed.py'),
           '--archive', str(SIM6B), '--overlay', str(OVERLAY),
           '--source', str(SIM6B / 'inject' / tag), '--duration', '100',
           '--tag', f'replay_{tag}']
    with open(logdir / f'{tag}.log', 'w') as f:
        r = subprocess.run(cmd, env=env, stdout=f, stderr=subprocess.STDOUT)
    return tag, r.returncode == 0, f'rc={r.returncode}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--phase', choices=['inject', 'replay', 'all'], default='all')
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--only', default=None, help='substring filter on tag')
    args = ap.parse_args()
    cases = [c for c in CASES if args.only is None or args.only in c[0]]
    if args.phase in ('inject', 'all'):
        with ThreadPoolExecutor(max_workers=6) as ex:
            for tag, ok, info in ex.map(inject, cases):
                print(f'[inject] {tag}: {"ok" if ok else "FAIL"} {info}', flush=True)
                if not ok:
                    raise SystemExit(1)
    if args.phase in ('replay', 'all'):
        t0 = time.time()
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            for tag, ok, info in ex.map(replay, list(enumerate(cases))):
                print(f'[replay] {tag}: {"ok" if ok else "FAIL"} {info} '
                      f'({time.time()-t0:.0f}s)', flush=True)
                if not ok:
                    raise SystemExit(1)


if __name__ == '__main__':
    main()
