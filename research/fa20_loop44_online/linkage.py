import numpy as np,csv,json
from pathlib import Path
from collections import Counter
p=list(csv.DictReader(next(Path('ndt_logs').glob('*.csv')).open()))
s=np.load('Seed.npz');a=np.load('A.npz')
u,i,j=np.intersect1d(a['t'],s['t'],return_indices=True)
print('A-Seed same timestamp',len(u),len(a['t']),len(s['t']),'max abs pose twist difference',abs(a['x'][i]-s['x'][j]).max())
print(Counter(r['backend'] for r in p),Counter(r['seed_source'] for r in p))
z=np.array([int(r['seed_stamp_ns']) for r in p]);k=np.searchsorted(s['t'],z).clip(1,len(s['t'])-1)
k-=(abs(s['t'][k-1]-z)<abs(s['t'][k]-z))
delta=s['t'][k]-z
print('NDT seed timestamps within 512ns',sum(abs(delta)<=512),len(k),'ns',np.percentile(abs(delta),[50,95,99,100]))
print('profile record drop max',max(int(r['profiling_dropped_records']) for r in p))
wins=json.load(open('windows.json'))
l=np.array([int(r['sensor_stamp_ns']) for r in p])
e={}
for r in csv.DictReader(open('event_trace.csv')):
 if r['source']=='LIDAR':e.setdefault(int(r['event_stamp_ns']),[]).append(r['measurement_fused'])
out=open('match.csv','w');w=csv.writer(out)
w.writerow('scan_ns seed_ns nearest_delta_ns converged success valid fused queue_drop ms reason'.split())
for r,t,h,b in zip(p,l,z,delta):w.writerow([t,h,b,r['converged'],r['success'],r['measurement_valid'],'|'.join(e.get(t,[])),r['queue_drop_since_last'],r['matching_total_ms'],r['exit_reason']])
out.close()
for name,(lo,hi) in {'full':(0,2**62),**wins}.items():
 q=[r for r,t in zip(p,l) if lo<=t<hi]
 bad=[r for r in q if r['converged']!='1' or r['success']!='1']
 print(name,'n bad fused_bad drops P95_ms',len(q),len(bad),sum(e.get(int(r['sensor_stamp_ns']))==['1'] for r in bad),sum(int(r['queue_drop_since_last']) for r in q),round(np.percentile([float(r['matching_total_ms']) for r in q],95),3))
for m in ['C20','C50']:
 d=np.load(m+'.npz');b=np.load('B.npz')
 print(m,'vs B angular velocity diff',np.percentile(np.linalg.norm(d['x'][:,10:]-b['x'][:,10:],axis=1),[50,95,99,100]))
