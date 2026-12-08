#!/usr/bin/env python3
"""Score SIM-6B T1 anomaly replays against GT and the same-grid normal baseline.

For every completed replay under SIM6B/replays, report absolute GT error around
the injected window, and the case-minus-baseline difference evaluated on the
same timestamps. The baseline is the 200 s normal replay of the same source.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import sim6b_common as C

SIM6B = C.SIM6B


def state_uri(run):
    out = run / 'ros_outputs'
    return out if out.is_dir() else None


def yaw_series(q, t):
    rot = q if isinstance(q, Rotation) else Rotation.from_quat(q)
    yaw = np.unwrap(rot.as_euler('xyz')[:, 2])
    return yaw


def wrap(a):
    return np.remainder(a + np.pi, 2 * np.pi) - np.pi


def window_metrics(mask, err, yaw_err):
    if mask.sum() == 0:
        return None
    a, c, xy = err['along'][mask], err['cross'][mask], err['xy'][mask]
    return {
        'n': int(mask.sum()),
        'max_abs_along': float(np.abs(a).max()),
        'max_abs_cross': float(np.abs(c).max()),
        'max_xy': float(xy.max()),
        'p95_xy': float(np.percentile(xy, 95)),
        'rms_xy': float(np.sqrt(np.mean(xy ** 2))),
        'max_abs_yaw_deg': float(np.degrees(np.abs(yaw_err[mask]).max())),
        'mean_along': float(a.mean()),
        'mean_cross': float(c.mean()),
    }


def delta(cur, base, keys):
    if cur is None or base is None:
        return None
    return {f'd_{k}': cur[k] - base[k] for k in keys}


def trace_stats(run, t0, w0, w1):
    rows = list(csv.DictReader(open(run / 'event_trace.csv')))
    src = {}
    for r in rows:
        src.setdefault(r['source'], []).append(r)

    def in_win(r):
        t = (int(r['event_stamp_ns']) - t0) * 1e-9
        return w0 - 0.2 <= t <= w1 + 0.2

    lidar = src.get('LIDAR', [])
    win = [r for r in lidar if in_win(r)]
    rej = [r for r in win if 'ACCEPT' not in r.get('reason', '')]
    reasons = {}
    for r in rej:
        reasons[r['reason']] = reasons.get(r['reason'], 0) + 1
    nis = [float(r['nis']) for r in win if r['nis'] not in ('', 'nan')]
    return {
        'lidar_events': len(win),
        'lidar_rejected': len(rej),
        'lidar_reasons': reasons,
        'max_nis': float(np.nanmax(nis)) if nis else None,
        'kistler_events': sum(1 for r in src.get('KISTLER', []) if in_win(r)),
        'kistler_rejected': sum(1 for r in src.get('KISTLER', [])
                                if in_win(r) and r['accepted'] != '1'),
        'wheel_events': sum(1 for r in src.get('WHEEL', []) if in_win(r)),
        'wheel_rejected': sum(1 for r in src.get('WHEEL', [])
                              if in_win(r) and r['accepted'] != '1'),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--baseline', type=Path,
                    default=SIM6B / 'replays/baseline_200s')
    ap.add_argument('--out', type=Path,
                    default=SIM6B / 't1_analysis.json')
    ap.add_argument('--only', default=None)
    args = ap.parse_args()

    gt = C.load_gt()
    gt_span = (gt['t'][0], gt['t'][-1])

    base_err = None
    if (args.baseline / 'COMPLETE').is_file() and state_uri(args.baseline):
        bt, bp, bq = C.load_state(state_uri(args.baseline))
        bgrid = bt[(bt >= gt_span[0]) & (bt <= gt_span[1])]
        base_err = C.error_series(gt, (bt, bp, bq), bgrid)
        base_err['yaw_err'] = wrap(np.interp(bgrid, bt, yaw_series(bq, bt)) -
                                   np.interp(bgrid, gt['t'], gt['yaw']))
        base_err['t'] = bgrid

    report = {'baseline': str(args.baseline) if base_err else None, 'cases': {}}
    for run in sorted((SIM6B / 'replays').glob('replay_*')):
        tag = run.name.removeprefix('replay_')
        if args.only and args.only not in tag:
            continue
        if not (run / 'COMPLETE').is_file() or state_uri(run) is None:
            continue
        man = run.parent.parent / 'inject' / tag / 'sim6b_manifest.yaml'
        if not man.is_file():
            continue
        info = {}
        for line in man.read_text().splitlines():
            if ':' in line and not line.startswith(' ') and not line.startswith('counts'):
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip().strip('"')
        w0, w1 = float(info['start_s']), float(info['end_s'])
        mode = info.get('resolved_mode', info.get('mode', 'single'))
        if mode == 'single' or w1 <= w0:
            w1 = w0 + 0.5
        rows = list(csv.DictReader(open(run / 'event_trace.csv')))
        lidar_rows = [r for r in rows if r['source'] == 'LIDAR']
        if not lidar_rows:
            continue
        t_abs = int(lidar_rows[0]['event_stamp_ns'])
        # Window anchor is the first LiDAR Header of the injected source, which
        # precedes the replay epoch; recover it from the injected manifest time
        # base: first LIDAR header of the original archive is the epoch origin.
        ts, ps, qs = C.load_state(state_uri(run))
        offset_ns = t_abs  # first LIDAR in trace, nanoseconds
        offset = offset_ns * 1e-9
        w0_abs, w1_abs = offset + w0, offset + w1
        grid = ts[(ts >= w0_abs - 20) & (ts <= w1_abs + 40)]
        grid = grid[(grid >= gt_span[0]) & (grid <= gt_span[1])]
        if len(grid) < 10:
            continue
        err = C.error_series(gt, (ts, ps, qs), grid)
        yaw_err = wrap(np.interp(grid, ts, yaw_series(qs, ts)) -
                       np.interp(grid, gt['t'], gt['yaw']))
        err['t'] = grid
        rel = grid - offset
        pre = (rel >= w0 - 15) & (rel < w0 - 1)
        during = (rel >= w0) & (rel <= w1)
        bridge_end = w1 + (15. if mode.startswith('drop') else 5.)
        bridge = (rel > w1) & (rel <= bridge_end)
        post = (rel > bridge_end + 5) & (rel <= bridge_end + 20)
        case = {'mode': mode, 'window_s': [w0, w1],
                'pre': window_metrics(pre, err, yaw_err),
                'during': window_metrics(during, err, yaw_err),
                'bridge': window_metrics(bridge, err, yaw_err),
                'post': window_metrics(post, err, yaw_err),
                'trace': trace_stats(run, offset_ns, w0, w1)}
        if base_err is not None:
            for name in ('pre', 'during', 'bridge', 'post'):
                m = {'pre': pre, 'during': during, 'bridge': bridge, 'post': post}[name]
                if m.sum() == 0 or grid.max() > base_err['t'].max():
                    continue
                b_along = np.interp(grid[m], base_err['t'], base_err['along'])
                b_cross = np.interp(grid[m], base_err['t'], base_err['cross'])
                b_xy = np.interp(grid[m], base_err['t'], base_err['xy'])
                b_yaw = np.interp(grid[m], base_err['t'], base_err['yaw_err'])
                bmask = np.ones(m.sum(), bool)
                bm = {'n': int(m.sum()),
                      'max_abs_along': float(np.abs(b_along).max()),
                      'max_abs_cross': float(np.abs(b_cross).max()),
                      'max_xy': float(b_xy.max()),
                      'p95_xy': float(np.percentile(b_xy, 95)),
                      'rms_xy': float(np.sqrt(np.mean(b_xy ** 2))),
                      'max_abs_yaw_deg': float(np.degrees(np.abs(b_yaw).max())),
                      'mean_along': float(b_along.mean()),
                      'mean_cross': float(b_cross.mean())}
                case[f'baseline_{name}'] = bm
                case[f'difference_{name}'] = delta(
                    case[name], bm, ('max_abs_along', 'max_abs_cross', 'max_xy',
                                     'p95_xy', 'rms_xy', 'max_abs_yaw_deg'))
        report['cases'][tag] = case
        d = case.get('difference_during') or {}
        print(f"{tag:32s} {mode:8s} during max_xy={case['during']['max_xy']:.3f} "
              f"dmax_xy={d.get('d_max_xy', float('nan')):+.3f} "
              f"bridge={case['bridge']['max_xy'] if case['bridge'] else float('nan'):.3f} "
              f"rej={case['trace']['lidar_rejected']}", flush=True)

    args.out.write_text(json.dumps(report, indent=2))
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
