#!/usr/bin/env python3
"""T0: locate the post-recovery error amplification in SIM-6A drop_50_55."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import sim6b_common as C


def load_state_trace(path):
    cols = {}
    with open(path) as f:
        r = csv.reader(f)
        header = next(r)
        data = np.array([[float(v) for v in row] for row in r])
    for i, name in enumerate(header):
        cols[name] = data[:, i]
    return cols


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drop', type=Path, default=C.SIM6A / 'replays/drop_replay_v4')
    ap.add_argument('--baseline', type=Path, default=C.SIM6A / 'replays/baseline_100s')
    ap.add_argument('--start-s', type=float, default=50.)
    ap.add_argument('--end-s', type=float, default=55.)
    ap.add_argument('--out', type=Path, default=C.SIM6B / 't0_analysis.json')
    args = ap.parse_args()

    gt = C.load_gt()
    tb, pb, qb = C.load_state(args.baseline / 'ros_outputs')
    td, pd, qd = C.load_state(args.drop / 'ros_outputs')

    # common GT grid, same criterion as score_common
    t_grid = gt['t']
    mask = (t_grid >= max(tb[0], td[0])) & (t_grid <= min(tb[-1], td[-1]))

    def interp_state(t, p, q, grid):
        pos = np.column_stack([np.interp(grid, t, p[:, j]) for j in range(3)])
        from scipy.spatial.transform import Rotation, Slerp
        rot = Slerp(t, q)(grid)
        return pos, rot

    t_grid = t_grid[mask]
    gpos = np.column_stack([np.interp(t_grid, gt['t'], gt['p'][:, j]) for j in range(3)])
    gv = np.column_stack([np.interp(t_grid, gt['t'], gt['v'][:, j]) for j in range(3)])

    def errors(t, p, q):
        from scipy.spatial.transform import Rotation, Slerp
        pos = np.column_stack([np.interp(t_grid, t, p[:, j]) for j in range(3)])
        rot = Slerp(t, q)(t_grid)
        gq = Slerp(gt['t'], gt['q'])(t_grid)
        d = pos - gpos
        tangent = gv[:, :2] / np.maximum(np.linalg.norm(gv[:, :2], axis=1)[:, None], 1e-9)
        lateral = np.column_stack([-tangent[:, 1], tangent[:, 0]])
        along = np.sum(d[:, :2] * tangent, axis=1)
        cross = np.sum(d[:, :2] * lateral, axis=1)
        xy = np.linalg.norm(d[:, :2], axis=1)
        eyaw = (rot * gq.inv()).as_euler('xyz', degrees=True)[:, 2]
        eyaw = (eyaw + 180) % 360 - 180
        return dict(pos=pos, along=along, cross=cross, xy=xy, eyaw=eyaw)

    eb = errors(tb, pb, qb)
    ed = errors(td, pd, qd)

    # align windows to the first LiDAR header of the injected bag
    lid = C.read_msgs(C.SIM6A / 'drop_50_55_v3', C.LIDAR_TOPIC,
                      'eskf_localizer/msg/LidarMatch')
    t_lid0 = C.stamp(lid[0].pose.header)
    rel = t_grid - t_lid0
    win = (rel >= args.start_s) & (rel < args.end_s)
    post = rel >= args.end_s
    post15 = post & (rel < args.end_s + 15)

    def stats(x, m):
        if not m.any():
            return {}
        return {'n': int(m.sum()), 'rmse': float(np.sqrt(np.mean(x[m] ** 2))),
                'p95': float(np.percentile(np.abs(x[m]), 95)),
                'max': float(np.max(np.abs(x[m])))}

    report = {'lidar_t0_ns': int(t_lid0 * 1e9), 'window_s': [args.start_s, args.end_s],
              'phases': {}}
    for name, e in (('drop', ed), ('baseline', eb)):
        report['phases'][name] = {
            'pre_10s': {k: stats(e[k], (rel >= args.start_s - 10) & (rel < args.start_s))
                        for k in ('xy', 'along', 'cross', 'eyaw')},
            'during': {k: stats(e[k], win) for k in ('xy', 'along', 'cross', 'eyaw')},
            'post15': {k: stats(e[k], post15) for k in ('xy', 'along', 'cross', 'eyaw')},
            'post_rest': {k: stats(e[k], post & (rel >= args.end_s + 15))
                          for k in ('xy', 'along', 'cross', 'eyaw')},
        }

    # first crossing of several thresholds after recovery
    crossings = {}
    for thr in (0.5, 1.0, 2.0, 2.5):
        idx = np.where(post & (ed['xy'] > thr))[0]
        crossings[str(thr)] = (None if not idx.size else
                               {'rel_s': float(rel[idx[0]]),
                                'stamp_ns': int(t_grid[idx[0]] * 1e9),
                                'xy': float(ed['xy'][idx[0]]),
                                'baseline_xy': float(eb['xy'][idx[0]])})
    report['first_crossings'] = crossings

    # peak after recovery
    post_idx = np.where(post)[0]
    peak = post_idx[np.argmax(ed['xy'][post_idx])]
    report['post_peak'] = {
        'rel_s': float(rel[peak]), 'stamp_ns': int(t_grid[peak] * 1e9),
        'xy': float(ed['xy'][peak]), 'along': float(ed['along'][peak]),
        'cross': float(ed['cross'][peak]), 'yaw_deg': float(ed['eyaw'][peak]),
        'baseline_xy': float(eb['xy'][peak]), 'baseline_along': float(eb['along'][peak]),
        'baseline_cross': float(eb['cross'][peak]),
        'est': ed['pos'][peak].tolist(), 'gt': gpos[peak].tolist(),
    }

    # event trace around the first 2 m crossing
    tr = list(csv.DictReader(open(args.drop / 'event_trace.csv')))
    rows = []
    for r in tr:
        if r['source'] != 'LIDAR':
            continue
        rows.append(r)
    t_ev = np.array([int(r['event_stamp_ns']) for r in rows]) * 1e-9
    sel = (t_ev >= t_lid0 + args.end_s - 1.5) & (t_ev <= t_lid0 + args.end_s + 15.)
    ev = []
    for r, tt in zip(np.array(rows, dtype=object)[sel], t_ev[sel]):
        ev.append({'rel_s': round(float(tt - t_lid0), 3), 'accepted': int(r['accepted']),
                   'reason': r['reason'], 'revised': int(r['revised']),
                   'before_x': float(r['before_x']), 'before_y': float(r['before_y']),
                   'after_x': float(r['after_x']), 'after_y': float(r['after_y']),
                   'dx': float(r['dx']), 'dy': float(r['dy']), 'dyaw': float(r['dyaw']),
                   'forward': float(r['forward']), 'lateral': float(r['lateral']),
                   'nis': float(r['nis']),
                   'innov_xy': (float(r['innovation0']), float(r['innovation1'])),
                   'before_vx': float(r['before_vx']), 'after_vx': float(r['after_vx']),
                   'before_vy': float(r['before_vy']), 'after_vy': float(r['after_vy'])})
    report['lidar_events_post'] = ev

    # state trace around recovery: covariance diagonal, velocity, bias
    st = load_state_trace(args.drop / 'state_trace.csv')
    ts = st['stamp_ns'] * 1e-9
    sel = (ts >= t_lid0 + args.end_s - 1.0) & (ts <= t_lid0 + args.end_s + 16.)
    keys = ['px', 'py', 'vx', 'vy', 'P0_0', 'P1_1', 'P3_3', 'P4_4', 'P8_8', 'bgz', 'bax', 'bay']
    dense = []
    for i in np.where(sel)[0]:
        dense.append({'rel_s': round(float(ts[i] - t_lid0), 3),
                      **{k: float(st[k][i]) for k in keys}})
    report['state_trace_post'] = dense

    args.out.write_text(json.dumps(report, indent=2))
    print(json.dumps({'phases': report['phases'], 'first_crossings': crossings,
                      'post_peak': report['post_peak']}, indent=2))


if __name__ == '__main__':
    main()
