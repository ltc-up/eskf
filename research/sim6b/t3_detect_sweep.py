#!/usr/bin/env python3
"""Open-loop detection check of the implemented innovation monitor.

Reproduces LidarObservationManager's monitor recursion (level + increment test,
gap reset, settle frames, latch/release) on the detector-off event traces, so
detection rate, latency and false alarms are measured before closed-loop runs.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import sim6b_common as C
import t3_design_monitor as D

CH = D.CH
DEFAULT = dict(
    normal_scale=[0.1315, 0.1223, 0.2011, 0.2241, 0.0712, 0.0870],
    delta_threshold=[8.0, 3.5, 10.5, 10.5, 9.0, 3.0],
    level_threshold=[8.0, 6.0, 14.0, 13.0, 9.5, 8.0],
    release_ratio=0.5, release_frames=3, max_isolation_frames=50,
    settle_frames=1, gap_s=0.5)


def monitor(ts, nu, cfg):
    z = nu / np.asarray(cfg['normal_scale'])
    level = np.asarray(cfg['level_threshold'])
    delta = np.asarray(cfg['delta_threshold'])
    stat = np.zeros(len(ts))
    faulted = np.zeros(len(ts), bool)
    last = None
    settle = 0
    iso = rel = 0
    state = False
    for i in range(len(ts)):
        if i and ts[i] - ts[i - 1] > cfg['gap_s']:
            last = None
            settle = 0
            state = False
            iso = rel = 0
        s = float(np.max(np.abs(z[i]) / level))
        tested = last is not None and settle == 0
        if tested:
            step = np.abs(z[i] - last)
            s = max(s, float(np.max(step / delta)))
            trigger = s > 1.
            if not state and trigger:
                state = True
                iso = rel = 0
            if state:
                iso += 1
                rel = rel + 1 if s < cfg['release_ratio'] else 0
                if rel >= cfg['release_frames'] or iso >= cfg['max_isolation_frames']:
                    state = False
                    rel = iso = 0
        elif last is None:
            settle = cfg['settle_frames']
        else:
            settle -= 1
        last = z[i]
        stat[i] = s
        faulted[i] = state
    return stat, faulted


def manifest_window(run):
    tag = run.name.removeprefix('replay_')
    man = run.parent.parent / 'inject' / tag / 'sim6b_manifest.yaml'
    info = {}
    if man.is_file():
        for line in man.read_text().splitlines():
            if ':' in line and not line.startswith(' '):
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip().strip('"')
    return info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, default=C.SIM6B / 't3_detection_sweep.json')
    args = ap.parse_args()
    cfg = DEFAULT
    ts, nu, acc = D.load_run(C.SIM6B / 'replays/baseline_200s')
    stat, faulted = monitor(ts, nu, cfg)
    normal = {'n': int(len(ts)), 'n_faulted': int(faulted.sum()),
              'faulted_s': float(faulted.sum() * 0.1),
              'fault_times_s': ts[faulted][:20].round(2).tolist(),
              'max_stat': float(stat.max()),
              'run': 'baseline_200s'}
    report = {'config': {k: (v if not isinstance(v, list) else v) for k, v in cfg.items()},
              'normal': normal, 'cases': {}}
    for run in sorted((C.SIM6B / 'replays').glob('replay_*')):
        tag = run.name.removeprefix('replay_')
        if not (run / 'event_trace.csv').is_file():
            continue
        info = manifest_window(run)
        if 'start_s' not in info:
            continue
        ts2, nu2, acc2 = D.load_run(run)
        stat2, fault2 = monitor(ts2, nu2, cfg)
        w0, w1 = float(info['start_s']), float(info['end_s'])
        mode = info.get('resolved_mode', info.get('mode', ''))
        if mode == 'single' or w1 <= w0:
            w1 = w0 + 0.5
        win = (ts2 >= w0) & (ts2 <= w1)
        pre = (ts2 >= w0 - 5) & (ts2 < w0)
        alarm = fault2 | (stat2 > 1.)
        first = None
        if alarm.any():
            first = float(ts2[np.argmax(alarm)])
        in_win = bool(alarm[win].any())
        fault_in_win = int(fault2[win].sum())
        # which channel is closest to its threshold at the first alarm
        ch = None
        if alarm.any():
            i = int(np.argmax(alarm))
            i0 = max(i - 1, 0)
            zi = nu2[i] / np.asarray(cfg['normal_scale'])
            z0 = nu2[i0] / np.asarray(cfg['normal_scale'])
            score = np.maximum(np.abs(zi) / np.asarray(cfg['level_threshold']),
                               np.abs(zi - z0) / np.asarray(cfg['delta_threshold']))
            ch = CH[int(np.argmax(score))]
        report['cases'][tag] = {
            'mode': mode, 'window': [w0, w1],
            'alarm_in_window': in_win,
            'first_alarm_s': first,
            'latency_s': None if first is None else round(first - w0, 2),
            'fault_frames_in_window': fault_in_win,
            'fault_frames_pre5s': int(fault2[pre].sum()),
            'max_stat_window': float(stat2[win].max()) if win.any() else None,
            'max_stat_before_window': float(stat2[ts2 < w0].max()) if (ts2 < w0).any() else None,
            'channel': ch,
            'n_rejected': int((acc2 == 0).sum()),
        }
        c = report['cases'][tag]
        print(f"{tag:30s} {mode:14s} alarm={in_win} lat={c['latency_s']} "
              f"faults={fault_in_win} maxs={c['max_stat_window']} ch={ch}", flush=True)
    args.out.write_text(json.dumps(report, indent=2))
    print('wrote', args.out)


if __name__ == '__main__':
    main()
