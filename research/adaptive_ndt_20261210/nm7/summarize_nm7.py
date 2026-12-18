#!/usr/bin/env python3
"""Summarize frozen NM6/NM7 Source results and exact-header ESKF replay qualification.

Read-only: all experiment artifacts stay on the external volume. The archived
state is IMU-centered while research branch output is base_link-centered.
"""
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path('/media/ltc/新加卷/autoeagle')
NM6 = ROOT / 'eskf_data/experiments/phase_nm6_input_chain_2026-12-11'
NM7 = ROOT / 'eskf_data/experiments/phase_nm7_motion_2026-12-11'
ARCHIVE = ROOT / 'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/states.csv'
LEVER = np.array([1.465, -0.172, 0.353])


def read_csv(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def source_summary():
    rows = json.loads((NM6 / 'full_eval.json').read_text())['rows']
    rows += json.loads((NM7 / 'source_remaining_eval.json').read_text())['rows']
    out = {}
    for window in sorted({r['window'] for r in rows}):
        frames = sorted({r['frame'] for r in rows if r['window'] == window})
        paired = []
        for frame in frames:
            arms = {r['arm']: r for r in rows if r['window'] == window and r['frame'] == frame}
            baseline = arms.get('archive08') or arms.get('regen08')
            test = arms.get('voxel02')
            if baseline is None or test is None:
                continue
            paired.append(abs(baseline['lateral_m']) - abs(test['lateral_m']))
        out[str(window)] = {'frames': len(paired), 'median_paired_lateral_gain_cm': float(np.median(paired) * 100)}
    return out


def replay_qualification():
    archive = read_csv(ARCHIVE)
    at = np.array([int(r['stamp_ns']) for r in archive], dtype=np.int64)
    ap = np.array([[float(r[k]) for k in ('px', 'py', 'pz')] for r in archive])
    aq = Rotation.from_quat([[float(r['q' + k]) for k in 'xyzw'] for r in archive])
    ap -= aq.apply(LEVER)
    out = {}
    for window in ('49.1', '85.8', '118.6', '145.3', '197.7'):
        replay = [r for r in read_csv(NM7 / f'arrival_{window}.csv') if r['branch'] == '2']
        rt = np.array([int(r['stamp_ns']) for r in replay], dtype=np.int64)
        rp = np.array([[float(r[k]) for k in ('px', 'py')] for r in replay])
        select = (at >= rt.min()) & (at <= rt.max())
        tq = at[select]
        # Only the dense research trajectory is interpolated. Archive samples
        # remain at their exact native Header stamps; this is still an estimate
        # because the research output is spaced at 100 ms.
        interp = np.column_stack([np.interp(tq.astype(float), rt.astype(float), rp[:, j]) for j in range(2)])
        difference = np.linalg.norm(interp - ap[select, :2], axis=1)
        out[window] = {'archive_headers': len(tq), 'median_xy_difference_m': float(np.median(difference)),
                       'max_xy_difference_m': float(np.max(difference))}
    return out


def main():
    print(json.dumps({'source': source_summary(), 'replay_exact_archive_header': replay_qualification()}, indent=2))


if __name__ == '__main__':
    main()
