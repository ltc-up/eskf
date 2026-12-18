"""FA16 archived same-scan diagnostics; no playback or GPS timing fit."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from evaluation_windows import resolve_laps

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('run', type=Path)
p.add_argument('out', type=Path)
a = p.parse_args()
x = np.genfromtxt(a.run/'loop44/scans.csv', names=True, delimiter=',')
manifest = json.loads((a.run/'lap_selection.json').read_text())
origin = 1763205419874260329
windows = resolve_laps(manifest, 'all-usable')
lid = np.full(len(x), -1)
for lap in windows:
    mask = ((x['seconds'] >= (lap['start_ns']-origin)*1e-9) &
            (x['seconds'] < (lap['end_ns']-origin)*1e-9))
    lid[mask] = lap['id']
if any((a.out/f).exists() for f in ['same_scan.json','same_scan_by_cell.csv','same_scan.png']):
    p.error('Refusing to overwrite FA16 diagnostic files')


def stats(values):
    v = values[np.isfinite(values)]
    if not len(v):
        return {'n': 0}
    return dict(n=len(v), mean=float(v.mean()), std=float(v.std()),
                rmse=float(np.mean(v*v)**.5),
                p50=float(np.percentile(abs(v), 50)), p95=float(np.percentile(abs(v), 95)),
                p99=float(np.percentile(abs(v), 99)), max=float(abs(v).max()))


cells = (np.floor(x['x']/50).astype(int)*50, np.floor(x['y']/50).astype(int)*50)
grid = np.stack(cells, axis=1)
out = {}
for scope, ids in [('selected', manifest['selected_ids']), ('all_usable', [l['id'] for l in windows])]:
    m = np.isin(lid, ids)
    b, f = x['before_proxy'], x['after_proxy']
    near = (np.diff(x['seconds']) > 0) & (np.diff(x['seconds']) <= .075)
    same_lap = (lid[1:] == lid[:-1]) & m[1:] & m[:-1]
    valid = m & np.isfinite(x['long']+x['v']+x['acc']+x['yaw_rate'])
    y = x['long']
    D = np.column_stack((np.ones(len(x)), x['v'], x['acc'], x['yaw_rate']))
    coef = np.linalg.lstsq(D[valid, :2], y[valid], rcond=None)[0]
    cv = []
    for l in ids:
        te = valid & (lid == l)
        tr = valid & (lid != l)
        if not te.any() or not tr.any():
            continue
        # Score identical held-out rows for all models. Only common cells
        # have a spatial estimate in this fold.
        unique, inv = np.unique(grid[tr], axis=0, return_inverse=True)
        means = np.bincount(inv, weights=y[tr])/np.bincount(inv)
        lookup = dict(zip(map(tuple, unique), means))
        eligible = np.array([tuple(r) in lookup for r in grid])
        te &= eligible
        if not te.any():
            continue
        cv.append(dict(lap=l, n=int(te.sum()), speed_slope=float(np.linalg.lstsq(
            D[tr,:2], y[tr], rcond=None)[0][1]),
            fixed=stats(y[te]-y[tr].mean())['rmse'],
            spatial_50m=stats(y[te]-np.array([lookup[tuple(z)] for z in grid[te]]))['rmse'],
            speed=stats(y[te]-D[te,:2]@np.linalg.lstsq(D[tr,:2],y[tr],rcond=None)[0])['rmse'],
            speed_acc_yaw=stats(y[te]-D[te]@np.linalg.lstsq(D[tr],y[tr],rcond=None)[0])['rmse']))
    corr = {}
    for k in ('v', 'acc', 'yaw_rate', 'delay_ms', 'seed_age_ms'):
        ok = m & np.isfinite(x[k]+y)
        corr[k] = float(np.corrcoef(x[k][ok], y[ok])[0,1])
    out[scope] = dict(scan_long=stats(y[m]), scan_lat=stats(x['lat'][m]),
                      frontier_update_proxy=stats((f-b)[m]),
                      between_close_scan_proxy=stats((b[1:]-f[:-1])[near & same_lap]),
                      correlation=corr, intercept_m=coef[0], effective_speed_slope_s=coef[1],
                      leave_one_lap_out_common_cells=cv)
(a.out/'same_scan.json').write_text(json.dumps(out, indent=2)+'\n')
with (a.out/'same_scan_by_cell.csv').open('w', newline='') as f:
    wr = csv.writer(f)
    wr.writerow(('east_min_m','north_min_m','n','mean_long_m','mean_lat_m','mean_speed_m_s'))
    for cell in np.unique(grid[lid >= 0], axis=0):
        m = (lid >= 0) & (grid == cell).all(axis=1) & np.isfinite(x['long'])
        if m.any():
            wr.writerow((*cell, m.sum(), x['long'][m].mean(), x['lat'][m].mean(), x['v'][m].mean()))
fig, (ax, bx) = plt.subplots(1, 2, figsize=(11,4))
selected = np.isin(lid, manifest['selected_ids'])
ax.scatter(x['v'][lid >= 0],x['long'][lid >= 0],s=2,alpha=.13,label='Complete laps')
ax.scatter(x['v'][selected],x['long'][selected],s=2,alpha=.25,label='Preselected laps')
ax.set(xlabel='Kistler vx (m/s)',ylabel='Same-scan ESKF minus NDT, longitudinal (m)')
ax.legend()
im=bx.scatter(x['x'][lid >= 0],x['y'][lid >= 0],c=x['long'][lid >= 0],s=3,cmap='coolwarm')
bx.set(xlabel='Map east (m)',ylabel='Map north (m)',aspect='equal')
fig.colorbar(im,ax=bx,label='Longitudinal difference (m)')
fig.tight_layout()
fig.savefig(a.out/'same_scan.png',dpi=160)
