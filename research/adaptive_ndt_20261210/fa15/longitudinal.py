"""Same-scan ESKF minus NDT, no GPS fit. Coordinates in metres and seconds."""
import csv
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

run, pairs, out = map(Path, sys.argv[1:])
out.mkdir(exist_ok=True)
gps = np.genfromtxt(pairs, delimiter=',', names=True)
origin = int(round(np.median(gps['gps_epoch_ns'] - gps['course_seconds']*1e9)))
lever = [1.465 if origin > 1762000000000000000 else -.044, .172, .0403]


def stats(x):
    x = x[np.isfinite(x)]
    if not len(x):
        return {}
    return dict(n=len(x), mean=x.mean(), std=x.std(), rmse=np.mean(x*x)**.5,
                **dict(zip(['p50','p95','p99','max'], np.percentile(abs(x),[50,95,99,100]))))


def read(name, fields, source=None):
    with (run/name).open() as f:
        return np.array([[float(row[k]) for k in fields.split()] for row in csv.DictReader(f)
                         if source is None or row['source']==source])


def interp(x, t, y, gap):
    hi = np.clip(np.searchsorted(t,x),1,len(t)-1)
    ok = (x>=t[0]) & (x<=t[-1]) & (t[hi]-t[hi-1]<=gap)
    return np.where(ok,np.interp(x,t,y),np.nan)


def fit(v,y,t):
    good = np.isfinite(v+y+t)
    v,y,t = v[good],y[good],t[good]
    design = np.column_stack([np.ones(len(v)),v])
    coeff = np.linalg.lstsq(design,y,rcond=None)[0]
    cv = []
    for test in np.array_split(np.arange(len(t)),5):
        train = (t<t[test[0]]-1)|(t>t[test[-1]]+1)
        b = np.linalg.lstsq(design[train],y[train],rcond=None)[0]
        cv.append([b[1], stats(y[test]-design[test]@b)['rmse'],
                   stats(y[test]-y[train].mean())['rmse']])
    return dict(intercept_m=coeff[0],slope_s=coeff[1],fold_slope_rmse_constant=cv)


def project(d,h):
    return (d*h).sum(axis=1)


s = read('seed_trace.csv','state_header_ns px py pz qx qy qz qw')
t, keep = np.unique((s[:,0]-origin)*1e-9,return_index=True)
s = s[keep]
rotation = Rotation.from_quat(s[:,4:])
base = s[:,1:4]-rotation.apply(lever)
yaw = np.unwrap(rotation.as_euler('ZYX')[:,0])
event = read('event_trace.csv','event_stamp_ns m0 m1 frontier_age_ms dx dy before_x before_y after_x after_y frontier_before_ns frontier_after_ns accepted','LIDAR')
scan = (event[:,0]-origin)*1e-9
course = (scan>=gps['course_seconds'].min()) & (scan<=gps['course_seconds'].max())
event,scan=event[course],scan[course]
pos = np.column_stack([interp(scan,t,col,.05) for col in base[:,:2].T])
angle = interp(scan,t,yaw,.05)
h = np.column_stack([np.cos(angle),np.sin(angle)])
diff = pos-event[:,1:3]
long = project(diff,h)
lat = project(diff,h[:,::-1]*[-1,1])
k = read('event_trace.csv','event_stamp_ns m0','KISTLER')
kt,ix = np.unique((k[:,0]-origin)*1e-9,return_index=True)
speed = interp(scan,kt,k[ix,1],.1)
acc = (interp(scan+.25,kt,k[ix,1],.1)-interp(scan-.25,kt,k[ix,1],.1))/.5
rate = (interp(scan+.1,t,yaw,.05)-interp(scan-.1,t,yaw,.05))/.2
profile, = (run/'ndt_logs').glob('*.csv')
age = read(profile,'sensor_stamp_ns seed_dt_ms')
seed_age = interp(scan,(age[:,0]-origin)*1e-9,age[:,1],.12)
result = dict(scan_long=stats(long),scan_lat=stats(lat),fit=fit(speed,long,scan))
for key,x in dict(speed=speed,acc=acc,rate=rate,delay=event[:,3],seed_age=seed_age).items():
    valid = np.isfinite(x+long)
    result[key] = dict(correlation=np.corrcoef(x[valid],long[valid])[0,1],**stats(x))
# Evaluate actual IMU frontier against interpolated NDT IMU proxy.
# Use high-frequency orientation for the lever only, no fabricated scan posterior.
def frontier(stamp,xy):
    tt = (stamp-origin)*1e-9
    ref = np.column_stack([interp(tt,scan,col,.12) for col in event[:,1:3].T])
    offset = np.column_stack([interp(tt,t,col,.05) for col in rotation.apply(lever)[:,:2].T])
    return project(xy-offset-ref,h)


before = frontier(event[:,10],event[:,6:8])
after = frontier(event[:,11],event[:,8:10])
same = event[:,10]==event[:,11]
result['frontier_ndt_proxy'] = dict(before=stats(before[same]),after=stats(after[same]),
    update=stats((after-before)[same]),between=stats(before[1:]-after[:-1]),
    injection=stats(project(event[:,4:6],h)[same]))
gt = gps['course_seconds']
v = gps['speed_m_s']
result['kistler_minus_gps_speed'] = stats(interp(gt,kt,k[ix,1],.1)-v)
gacc = np.gradient(v,gt)
curve = abs(gps['yaw_rate_rad_s'])
groups = dict(all=v>=0,g1=gps['g1']==1,slow=v<10,medium=(v>=10)&(v<25),
              fast=v>=25,fast_curve=(v>=25)&(curve>=.1),fast_straight=(v>=25)&(curve<.04),
              braking=gacc<-2,accelerating=gacc>2)
groups.update({f'block_{int(i)}':(gt//30)==i for i in np.unique(gt//30)})
result['groups']={}
for key,mask in groups.items():
    block={}
    for label in ['ESKF','NDT','production_EKF']:
        x,y=[gps[f'{label}_{axis}_m'][mask] for axis in ('longitudinal','lateral')]
        block[label]=dict(long=stats(x),lat=stats(y),xy=stats(np.hypot(x,y)))
    result['groups'][key]=block
result['gps_pair_fit']=fit(v,gps['ESKF_longitudinal_m']-gps['NDT_longitudinal_m'],gt)
np.savetxt(out/'scans.csv',np.column_stack([scan,*event[:,1:3].T,long,lat,speed,acc,rate,event[:,3],seed_age,before,after]),
           delimiter=',',header='seconds,x,y,long,lat,v,acc,yaw_rate,delay_ms,seed_age_ms,before_proxy,after_proxy')

fig,ax=plt.subplots(1,2,figsize=(11,4))
ax[0].scatter(speed,long,s=1,alpha=.2)
ax[0].set(xlabel='Kistler vx (m/s)',ylabel='ESKF minus Match, longitudinal (m)')
im=ax[1].scatter(event[:,1],event[:,2],c=long,s=2,cmap='coolwarm',vmin=-.5,vmax=.5)
ax[1].axis('equal')
fig.colorbar(im,ax=ax[1],label='Longitudinal difference (m)')
fig.tight_layout()
fig.savefig(out/'longitudinal.png',dpi=150)

# Integrate signed velocity injections at the event frontier, preserving arrival order.
# This combines propagation and correction if the event advances the frontier.
contributions = {}
with (run/'event_trace.csv').open() as f:
    for row in csv.DictReader(f):
        stamp = (int(row['frontier_after_ns'])-origin)*1e-9
        if not scan[0] <= stamp <= scan[-1]:
            continue
        contributions.setdefault(row['source'],[]).append((
            stamp, float(row['after_vx'])-float(row['before_vx']),
            float(row['after_vy'])-float(row['before_vy']),
            float(row['dx']),float(row['dy'])))
result['event_frontier']={}
for key,rows in contributions.items():
    data=np.asarray(rows)
    theta=interp(data[:,0],t,yaw,.05)
    direction=np.column_stack([np.cos(theta),np.sin(theta)])
    result['event_frontier'][key]=dict(dv=stats(project(data[:,1:3],direction)),
                                       dp=stats(project(data[:,3:],direction)))

# Spatial cells use the same fixed ENU grid, irrespective of lap and travel speed.
cells = np.floor(event[:,1:3]/50).astype(int)
with (out/'grid.csv').open('w') as f:
    writer = csv.writer(f)
    writer.writerow(['east_min_m','north_min_m','n','mean_long_m','rmse_long_m','mean_lat_m'])
    for cell in np.unique(cells,axis=0):
        m = (cells==cell).all(axis=1) & np.isfinite(long)
        if m.any():
            writer.writerow([*(50*cell),m.sum(),long[m].mean(),np.mean(long[m]**2)**.5,lat[m].mean()])


# Compare speed on straight, nearly steady stretches to reduce slip, acceleration
# and lever-arm confounding. GPS velocity remains a horizontal speed magnitude.
dv = interp(gt,kt,k[ix,1],.1)-v
steady = (curve<.04)&(abs(gacc)<.5)&(v>5)
result['steady_speed_error']=stats(dv[steady])
result['steady_speed_fraction']=stats(dv[steady]/v[steady])
for name,mask in groups.items():
    result['groups'][name]['kistler_minus_gps_speed']=stats(dv[mask])
if (run/'lap_selection.json').exists():
    laps=json.loads((run/'lap_selection.json').read_text())['all_laps']
    result['laps']={}
    for lap in laps:
        mask=(gps['gps_epoch_ns']>=lap['start_ns'])&(gps['gps_epoch_ns']<lap['end_ns'])
        result['laps'][lap['id']]={k:stats(gps[k+'_longitudinal_m'][mask])
                                  for k in ['ESKF','NDT','production_EKF']}
(out/'analysis.json').write_text(json.dumps(result,indent=2))
