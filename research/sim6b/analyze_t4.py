#!/usr/bin/env python3
"""Compare candidate monitor replays against the detector-off replays.

Both runs consume the same injected source with the same duration and
initialization, so error differences on a common timestamp grid are
attributable to the monitor's update decisions. Detection statistics come
directly from the candidate event trace (monitor_faulted column).
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import sim6b_common as C

SIM6B = C.SIM6B


def load_state_q(uri):
    return C.load_state(uri)


def yaw_series(q):
    rot = q if isinstance(q, Rotation) else Rotation.from_quat(q)
    return np.unwrap(rot.as_euler('xyz')[:, 2])


def wrap(a):
    return np.remainder(a + np.pi, 2 * np.pi) - np.pi


def window_metrics(mask, err, yaw_err, extra=None):
    if mask.sum() == 0:
        return None
    a, c, xy = err['along'][mask], err['cross'][mask], err['xy'][mask]
    m = {
        'n': int(mask.sum()),
        'max_abs_along': float(np.abs(a).max()),
        'max_abs_cross': float(np.abs(c).max()),
        'max_xy': float(xy.max()),
        'p95_xy': float(np.percentile(xy, 95)),
        'rms_xy': float(np.sqrt(np.mean(xy ** 2))),
        'max_abs_yaw_deg': float(np.degrees(np.abs(yaw_err[mask]).max())),
    }
    if extra is not None:
        m.update(extra(mask))
    return m


def manifest(run):
    tag = run.name
    for prefix in ('cand_downweight_', 'cand_isolate_', 'replay_'):
        if tag.startswith(prefix):
            tag = tag[len(prefix):]
            break
    man = SIM6B / 'inject' / tag / 'sim6b_manifest.yaml'
    info = {}
    if man.is_file():
        for line in man.read_text().splitlines():
            if ':' in line and not line.startswith(' '):
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip().strip('"')
    return tag, info


def fault_episodes(t, faulted, lo, hi):
    sel = (t >= lo) & (t <= hi)
    tt, ff = t[sel], faulted[sel]
    if len(tt) == 0:
        return {'fault_frames': 0, 'episodes': 0, 'first_fault_s': None}
    rises = np.sum(ff[1:] & ~ff[:-1]) + int(ff[0])
    first = float(tt[np.argmax(ff)]) if ff.any() else None
    return {'fault_frames': int(ff.sum()), 'episodes': int(rises),
            'first_fault_s': first}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--action', default='downweight')
    ap.add_argument('--out', type=Path, default=None)
    ap.add_argument('--only', default=None)
    args = ap.parse_args()
    out = args.out or SIM6B / f't4_analysis_{args.action}.json'
    gt = C.load_gt()
    gspan = (gt['t'][0], gt['t'][-1])
    report = {'action': args.action, 'cases': {}}
    for run in sorted((SIM6B / 'replays').glob(f'cand_{args.action}_*')):
        tag, info = manifest(run)
        if args.only and args.only not in tag:
            continue
        if not (run / 'COMPLETE').is_file():
            continue
        off = SIM6B / 'replays' / (f'replay_{tag}' if tag != 'normal_200s' else 'baseline_200s')
        if not (off / 'COMPLETE').is_file():
            continue
        ct, cp, cq = load_state_q(run / 'ros_outputs')
        ot, op, oq = load_state_q(off / 'ros_outputs')
        mode = info.get('resolved_mode', 'normal')
        if info:
            w0, w1 = float(info['start_s']), float(info['end_s'])
            if mode == 'single' or w1 <= w0:
                w1 = w0 + 0.5
        else:
            w0, w1 = 0., gspan[1] - gspan[0]
        rows = list(csv.DictReader(open(run / 'event_trace.csv')))
        lid = [r for r in rows if r['source'] == 'LIDAR']
        if not lid:
            continue
        dup = sum(1 for r in lid if r.get('reason') == 'DUPLICATE_HEADER_STAMP')
        if dup:
            raise SystemExit(f'{tag}: {dup} duplicate LiDAR events -- '
                             'replays shared a DDS domain; rerun the matrix')
        t0 = int(lid[0]['event_stamp_ns'])
        t = (np.array([int(r['event_stamp_ns']) for r in lid]) - t0) * 1e-9
        faulted = np.array([r.get('monitor_faulted', '0') == '1' for r in lid])
        stat = np.array([float(r.get('monitor_statistic') or 'nan') for r in lid])
        reasons = {}
        for r in lid:
            rr = r.get('reason', '')
            if rr and 'ACCEPT' not in rr:
                reasons[rr] = reasons.get(rr, 0) + 1
        # common scoring grid: candidate state stamps around the window / whole run
        if tag == 'normal_200s':
            grid = ct[(ct >= gspan[0]) & (ct <= gspan[1])]
        else:
            off_s = t0 * 1e-9
            grid = ct[(ct >= off_s + w0 - 20) & (ct <= off_s + w1 + 40)]
            grid = grid[(grid >= gspan[0]) & (grid <= gspan[1])]
        if len(grid) < 10:
            continue
        cerr = C.error_series(gt, (ct, cp, cq), grid)
        oerr = C.error_series(gt, (ot, op, oq), grid)
        cyaw = wrap(np.interp(grid, ct, yaw_series(cq)) - np.interp(grid, gt['t'], gt['yaw']))
        oyaw = wrap(np.interp(grid, ot, yaw_series(oq)) - np.interp(grid, gt['t'], gt['yaw']))
        rel = grid - (t0 * 1e-9 if tag != 'normal_200s' else gspan[0])
        if tag == 'normal_200s':
            rel = grid - gspan[0]
            w1 = max(rel)
        pre = (rel >= w0 - 15) & (rel < w0 - 1) if tag != 'normal_200s' else np.zeros(len(rel), bool)
        during = (rel >= w0) & (rel <= w1)
        bridge_end = w1 + (15. if mode.startswith('drop') else 5.)
        bridge = (rel > w1) & (rel <= bridge_end)
        post = (rel > bridge_end + 5) & (rel <= bridge_end + 20)
        case = {'mode': mode, 'window': [w0, w1],
                'detection': fault_episodes(t, faulted, w0 - 2., w1 + bridge_end - w1 if tag != 'normal_200s' else w1),
                'fault_episodes_whole': fault_episodes(t, faulted, -1e9, 1e9),
                'max_stat_whole': float(np.nanmax(stat)) if np.isfinite(stat).any() else None,
                'lidar_events_in_window': int(((t >= w0) & (t <= w1)).sum()),
                'gate_reasons': reasons, 'metrics': {}}
        if tag == 'normal_200s':
            case['normal_all'] = {
                'xy_rmse': float(np.sqrt(np.mean(cerr['xy'] ** 2))),
                'xy_p95': float(np.percentile(cerr['xy'], 95)),
                'xy_p99': float(np.percentile(cerr['xy'], 99)),
                'xy_max': float(cerr['xy'].max()),
                'yaw_rms_deg': float(np.degrees(np.sqrt(np.mean(cyaw ** 2)))),
                'base_xy_rmse': float(np.sqrt(np.mean(oerr['xy'] ** 2))),
                'base_xy_p95': float(np.percentile(oerr['xy'], 95)),
                'base_xy_p99': float(np.percentile(oerr['xy'], 99)),
                'base_xy_max': float(oerr['xy'].max()),
                'base_yaw_rms_deg': float(np.degrees(np.sqrt(np.mean(oyaw ** 2)))),
                'faulted_s': float(faulted.sum() * 0.1)
            }
        else:
            for name, m in (('pre', pre), ('during', during), ('bridge', bridge), ('post', post)):
                cm = window_metrics(m, cerr, cyaw)
                bm = window_metrics(m, oerr, oyaw)
                if cm is None:
                    continue
                case['metrics'][name] = {'candidate': cm, 'off': bm,
                                         'delta_xy': cm['max_xy'] - bm['max_xy'],
                                         'delta_cross': cm['max_abs_cross'] - bm['max_abs_cross'],
                                         'delta_along': cm['max_abs_along'] - bm['max_abs_along'],
                                         'delta_yaw_deg': cm['max_abs_yaw_deg'] - bm['max_abs_yaw_deg']}
        report['cases'][tag] = case
        if tag == 'normal_200s':
            na = case['normal_all']
            print(f"{tag:28s} xy_rmse {na['xy_rmse']:.4f} (off {na['base_xy_rmse']:.4f}) "
                  f"p99 {na['xy_p99']:.3f} faults {case['fault_episodes_whole']['episodes']} "
                  f"({na['faulted_s']:.1f}s)", flush=True)
        else:
            d = case['metrics'].get('during', {})
            b = case['metrics'].get('bridge', {})
            det = case['detection']
            print(f"{tag:28s} {mode:12s} det={det['episodes']:2d} "
                  f"first={det['first_fault_s']} during_dxy={d.get('delta_xy', float('nan')):+.3f} "
                  f"bridge_dxy={b.get('delta_xy', float('nan')):+.3f}", flush=True)
    out.write_text(json.dumps(report, indent=2))
    print('wrote', out)


if __name__ == '__main__':
    main()
