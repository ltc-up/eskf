#!/usr/bin/env python3
"""T4 secondary metrics: continuity, recovery, residual error, covariance.

Reads the candidate replay set selected by t4_analysis_<action>.json and
computes, on the native 100 Hz state series:
  - max single-frame position step before/during/after the anomaly window
  - recovery time after the window (sustained |cross| < 0.3 m)
  - residual cross/XY error 5-10 s after the window
  - NEES (2-DOF position) consistency on the normal replay and in the
    roll_5 fault window
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim6b_common as C

SIM6B = C.SIM6B


def manifest(tag):
    man = SIM6B / 'inject' / tag / 'sim6b_manifest.yaml'
    info = {}
    if man.is_file():
        for line in man.read_text().splitlines():
            if ':' in line and not line.startswith(' '):
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip().strip('"')
    return info


def state_with_cov(uri):
    msgs = C.read_msgs(uri, C.STATE_TOPIC, 'nav_msgs/msg/Odometry')
    t = np.array([C.stamp(m.header) for m in msgs])
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y,
                   m.pose.pose.position.z] for m in msgs])
    cov = np.array([m.pose.covariance for m in msgs])
    order = np.argsort(t)
    return t[order], p[order], cov[order]


def trace_lidar(run):
    rows = list(csv.DictReader(open(run / 'event_trace.csv')))
    lid = [r for r in rows if r['source'] == 'LIDAR']
    return lid, int(lid[0]['event_stamp_ns']) * 1e-9


def max_step(rel, p, lo, hi):
    d = np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1)
    m = (rel[1:] >= lo) & (rel[1:] <= hi)
    return float(d[m].max()) if m.any() else None


def recovery_time(rel, cross, t_end):
    # first time after the window from which |cross| stays < 0.3 m for 1 s
    after = rel > t_end
    if not after.any():
        return None
    ok = np.abs(cross) < 0.3
    for i in range(len(rel)):
        if rel[i] <= t_end:
            continue
        j = np.searchsorted(rel, rel[i] + 1.0)
        if j > len(rel):
            break
        if ok[i:min(j + 1, len(rel))].all():
            return float(rel[i] - t_end)
    return None


def nees(uri, gt, lo=None, hi=None):
    t, p, cov = state_with_cov(uri)
    if lo is not None:
        m = (t >= lo) & (t <= hi)
        t, p, cov = t[m], p[m], cov[m]
    ts, ps, qs = C.load_state(uri)
    grid = t[(t >= gt['t'].min()) & (t <= gt['t'].max())]
    grid = grid[(grid >= ts[0]) & (grid <= ts[-1])]
    if len(grid) < 10:
        return None
    e = C.error_series(gt, (ts, ps, qs), grid)
    px = np.interp(grid, t, p[:, 0])
    py = np.interp(grid, t, p[:, 1])
    gx = np.interp(grid, gt['t'], gt['p'][:, 0])
    gy = np.interp(grid, gt['t'], gt['p'][:, 1])
    ev = np.stack([px - gx, py - gy], axis=1)
    pxx = np.interp(grid, t, cov[:, 0])
    pyy = np.interp(grid, t, cov[:, 7])
    pxy_c = np.interp(grid, t, cov[:, 1])
    n = np.empty(len(grid))
    for i in range(len(grid)):
        P = np.array([[pxx[i], pxy_c[i]], [pxy_c[i], pyy[i]]])
        n[i] = ev[i] @ np.linalg.solve(P, ev[i])
    return {'nees_mean': float(np.nanmean(n)), 'nees_p95': float(np.nanpercentile(n, 95)),
            'xy_rms': float(np.sqrt(np.mean(e['xy'] ** 2))),
            'sqrt_trace_mean': float(np.nanmean(np.sqrt(pxx + pyy))),
            'n': int(len(grid))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--action', default='downweight')
    ap.add_argument('--out', type=Path, default=None)
    args = ap.parse_args()
    rep = json.loads((SIM6B / f't4_analysis_{args.action}.json').read_text())
    gt = C.load_gt()
    out = {'action': args.action, 'cases': {}, 'normal_nees': None}

    for run in sorted((SIM6B / 'replays').glob(f'cand_{args.action}_*')):
        tag = run.name[len(f'cand_{args.action}_'):]
        if not (run / 'COMPLETE').is_file():
            continue
        info = manifest(tag)
        if tag == 'normal_200s':
            out['normal_nees'] = nees(run / 'ros_outputs', gt)
            offn = nees(SIM6B / 'replays/baseline_200s/ros_outputs', gt)
            out['normal_nees']['baseline'] = offn
            continue
        if not info or rep['cases'].get(tag, {}).get('detection', {}).get('episodes', 0) == 0:
            continue
        w0, w1 = float(info['start_s']), float(info['end_s'])
        mode = info.get('resolved_mode', 'normal')
        if mode == 'single' or w1 <= w0:
            w1 = w0 + 0.5
        ct, cp, cq = C.load_state(run / 'ros_outputs')
        ot, op, oq = C.load_state(SIM6B / 'replays' / f'replay_{tag}' / 'ros_outputs')
        lid, t0 = trace_lidar(run)
        crel, orel = ct - t0, ot - t0
        g = (ct >= t0 + w0 - 15) & (ct <= t0 + w1 + 12)
        g = g & (ct >= gt['t'].min()) & (ct <= gt['t'].max())
        cerr = C.error_series(gt, (ct, cp, cq), ct[g])
        case = {'mode': mode, 'window': [w0, w1],
                'step_pre': max_step(crel, cp, w0 - 15, w0 - 1),
                'step_off_pre': max_step(orel, op, w0 - 15, w0 - 1),
                'step_during': max_step(crel, cp, w0, w1),
                'step_off_during': max_step(orel, op, w0, w1),
                'step_post': max_step(crel, cp, w1, min(w1 + 10, crel[-1])),
                'step_off_post': max_step(orel, op, w1, min(w1 + 10, orel[-1])),
                'recovery_s': recovery_time(ct[g] - t0, cerr['cross'], w1)}
        sel = (ct[g] - t0 >= w1 + 5) & (ct[g] - t0 <= w1 + 10)
        if sel.any():
            case['residual_cross'] = float(np.abs(cerr['cross'][sel]).max())
            case['residual_xy'] = float(cerr['xy'][sel].max())
        # R scale actually applied during faulted frames (trace R0)
        rs = [float(r['R0']) for r in lid if r.get('monitor_faulted') == '1']
        case['faulted_R0_median'] = float(np.median(rs)) if rs else None
        out['cases'][tag] = case
        print(f"{tag:28s} step pre/during/post {case['step_pre']:.3f}/"
              f"{case['step_during']:.3f}/{case['step_post']:.3f} "
              f"(off {case['step_off_post']:.3f}) rec={case['recovery_s']} "
              f"res_cross={case.get('residual_cross', float('nan')):.3f} "
              f"R0_fault={case['faulted_R0_median']}", flush=True)

    # covariance consistency in the roll_5 fault window for both runs
    roll = {}
    for name in (f'cand_{args.action}_roll_5_straight', 'replay_roll_5_straight'):
        uri = SIM6B / 'replays' / name / 'ros_outputs'
        lid, t0 = trace_lidar(SIM6B / 'replays' / name)
        roll[name] = nees(uri, gt, t0 + 74.0, t0 + 84.0)
    out['roll5_nees'] = roll
    if out['normal_nees']:
        n = out['normal_nees']
        print(f"normal NEES mean {n['nees_mean']:.2f} p95 {n['nees_p95']:.2f} "
              f"sqrt_tr {n['sqrt_trace_mean']:.3f} xy_rms {n['xy_rms']:.3f} "
              f"(baseline {n['baseline']['nees_mean']:.2f})")
    for k, v in roll.items():
        if v:
            print(f"roll5 74-84 {k:36s} NEES mean {v['nees_mean']:8.2f} "
                  f"p95 {v['nees_p95']:8.2f} sqrt_tr {v['sqrt_trace_mean']:.3f} "
                  f"xy_rms {v['xy_rms']:.3f}")
    outfile = args.out or SIM6B / f't4_extra_{args.action}.json'
    outfile.write_text(json.dumps(out, indent=2))
    print('wrote', outfile)


if __name__ == '__main__':
    main()
