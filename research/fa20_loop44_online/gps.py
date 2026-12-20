"""Compare Loop32 or Loop44 GPS1 epochs against replay tracks at base_link."""
import argparse
import json
import sqlite3

from pathlib import Path

import numpy as np
import csv
from scipy.spatial.transform import Rotation

p = argparse.ArgumentParser()
for name in ('run', 'bag', 'gps_csv', 'gps_npz'):
    p.add_argument(name, type=Path)
p.add_argument('--output', type=Path)
p.add_argument('--gps-ant1-x', type=float, default=3.247, help='GPS1 antenna x in base_link, metres')
p.add_argument('--live-profile', action='store_true', help='Use successful profile rows for an interim comparison while MCAP is open')
p.add_argument('--laps', type=Path, help='Loop44 fixed production gate selection JSON')
p.add_argument('--lap-scope', choices=('selected', 'all-usable'), default='selected',
               help='Primary preselected laps or explicit all-usable-lap sensitivity')
p.add_argument('--formal', action='store_true')
p.add_argument('--with-fa16', action='store_true')
a = p.parse_args()
if a.output and (a.output.exists() or a.output.with_suffix('.csv').exists()):
    p.error('Refusing to overwrite existing evaluation outputs')
origin = 1763205419874260329 if a.laps else 1760962504771398879
raw = np.load(a.gps_npz)
gps_ns = np.rint(raw['gps1__timestamp'] * 1e9).astype('int64') - 75_000_000
g = np.genfromtxt(a.gps_csv, delimiter=",", names=True)
ref_ns = np.rint(g["timestamp"] * 1e9).astype('int64')
idx = np.clip(np.searchsorted(ref_ns, gps_ns), 1, len(ref_ns) - 1)
idx -= (abs(ref_ns[idx-1] - gps_ns) < abs(ref_ns[idx] - gps_ns))
reference = g[idx]
valid = (abs(ref_ns[idx] - gps_ns) <= 1500) & (reference["truth_valid"] == 1)
time = (gps_ns-origin)*1e-9
course = (time >= 215.8) & (time <= 765.8)
selected_laps = None
if a.laps:
    from evaluation_windows import resolve_laps, within_laps
    selected_laps = resolve_laps(json.loads(a.laps.read_text()), a.lap_scope)
    course = within_laps(gps_ns, selected_laps)
if not course.any():
    p.error('No GPS epochs inside declared evaluation windows')
posu = raw['gps1__posu']
horizontal = np.linalg.norm(posu[:, :2], axis=1)
g0 = course & valid & (raw['gps1__fix'] == 8) & (raw['gps1__numsats'] >= 12)
g0 &= (horizontal <= .5) & (posu[:, 2] <= 1) & (raw['gps1__velu'] <= 1)
rot = Rotation.from_quat(np.column_stack([reference[k] for k in ('base_qx','base_qy','base_qz','base_qw')]))
ant = np.column_stack([reference[k] for k in ('ant1_enu_x','ant1_enu_y','ant1_enu_z')])
truth = (ant - rot.apply([a.gps_ant1_x, 0, .583]))[:, :2]
# GPS-only consistency check. Check raw antenna displacement against
# GPS Doppler velocity on adjacent otherwise qualified epochs.
vel = raw['gps1__velned'][:, [1, 0]]
gps_dt = np.diff(time)
displacement_error = np.linalg.norm(
    np.diff(ant[:, :2], axis=0) - .5 * (vel[1:] + vel[:-1]) * gps_dt[:, None], axis=1)
jump = g0[:-1] & g0[1:] & (gps_dt <= .3) & (displacement_error > 2.)
g0 &= ~(np.r_[False, jump] | np.r_[jump, False])
g1 = g0 & (horizontal <= .15) & (posu[:, 2] <= .5)
g1 &= np.r_[False, g1[:-1] & (gps_dt <= .3)] & np.r_[g1[1:] & (gps_dt <= .3), False]

heading = rot.apply([1,0,0])[:, :2]
heading /= np.linalg.norm(heading, axis=1)[:,None]

def interpolate(track, max_gap):
    unique = {t: (x,y) for t,x,y in track if np.isfinite(x) and np.isfinite(y)}
    stamp = np.array(sorted(unique),dtype='int64')
    if len(stamp)<2:
        return np.zeros_like(truth),np.zeros(len(truth),dtype=bool)
    pos = np.array([unique[t] for t in stamp])
    hi = np.clip(np.searchsorted(stamp, gps_ns), 1, len(stamp)-1)
    ok = (gps_ns >= stamp[0]) & (gps_ns <= stamp[-1]) & (stamp[hi]-stamp[hi-1] <= max_gap)
    xy = np.stack([np.interp(gps_ns-origin, stamp-origin, pos[:,c]) for c in (0,1)],axis=1)
    return xy-truth,ok

def metrics(values):
    return dict(rmse=float(np.sqrt(np.mean(values**2))),
                mean=float(values.mean()), std=float(values.std()), p50=float(np.quantile(abs(values),.5)),
                p95=float(np.quantile(abs(values),.95)), p99=float(np.quantile(abs(values),.99)),
                max=float(abs(values).max()))

speed=np.linalg.norm(raw['gps1__velned'][:,:2],axis=1)
yaw=np.unwrap(np.arctan2(heading[:,1],heading[:,0]))
dt=np.diff(time)
rate=np.full_like(time,np.nan)
adjacent = (dt > .1) & (dt <= .3) & course[:-1] & course[1:]
rate[1:] = np.divide(np.diff(yaw), dt, out=np.full_like(dt, np.nan), where=adjacent)
acc = np.full_like(time, np.nan)
acc[1:] = np.divide(np.diff(speed), dt, out=np.full_like(dt, np.nan), where=adjacent)
fast=speed>=25
from evaluation_windows import coverage_lengths
tracks={}
for k in ['A','B','C20','C50','NDT','production']:
 if k=='production':
  d=np.load(a.run/'production_pose_cache.npz');q=zip(d['stamp'],d['x'],d['y'])
 else:
  d=np.load(k+'.npz');q=zip(d['t'],*d['x'][:,:2].T)
 tracks[k]=interpolate(q,(120 if k=='NDT' else 50)*1000000)
common=np.logical_and.reduce([ok for _,ok in tracks.values()])
groups={'all':course,'turn':fast&(abs(rate)>=.10),'straight':fast&(abs(rate)<.04),'brake':acc< -2,'low':speed<10}
for lap in selected_laps:groups['lap'+str(lap['id'])]=within_laps(gps_ns,[lap])
e=np.load('corrections.npz')
big=e['t'][e['size']>=np.percentile(e['size'],99)]
j=np.searchsorted(big,gps_ns,'right')-1
groups['recent_top1pct']=(j>=0)&(gps_ns-big[j]<=100000000)
out=open('gps_'+a.lap_scope+'.csv','w');w=csv.writer(out)
w.writerow(['quality','group','track','own','common','coverage_s','axis',*metrics(np.ones(2))])
for name,good in [('G1',g1),('G0',g0)]:
 for group,mask in groups.items():
  m=good&mask&common
  if not m.any():continue
  for k,(v,ok) in tracks.items():
   for axis,x in [('xy',np.linalg.norm(v,axis=1)),('lon',(heading*v).sum(1)),('lat',heading[:,0]*v[:,1]-heading[:,1]*v[:,0])]:
    w.writerow([name,group,k,sum(good&mask&ok),m.sum(),sum(coverage_lengths(time,m)),axis,*metrics(x[m]).values()])
out.close()
m=common&g1
np.savez('epochs_'+a.lap_scope+'.npz',t=gps_ns[m],speed=speed[m],rate=rate[m],**{k:v[m] for k,(v,_) in tracks.items()})
for k,(v,_) in tracks.items():
 print(a.lap_scope,k,m.sum(),np.sqrt((v[m]**2).sum()/m.sum()))
