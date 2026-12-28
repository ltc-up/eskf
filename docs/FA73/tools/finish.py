from score import *
import json
def merge():
 for typ,name in [('cov','COVARIANCE'),('events','EVENT_BUDGET')]:
  save(name,[r for path in sorted(Path('.').glob('*_'+typ+'.csv')) for r in csv.DictReader(open(path))])
 save('HIGH_SPEED_COMPARISON',[r for p in ['HIGH_SPEED_COMPARISON.csv','GPS.csv'] for r in csv.DictReader(open(p)) if not(r['group'].startswith('GPS') and p!='GPS.csv')])
 checks={p.stem:json.load(open(p)) for p in Path('.').glob('*_checks.json')}
 Path('NUMERICAL.json').write_text(json.dumps(checks,indent=2))
 rows=[]
 for k,o in O.items():
  q=np.load(k+'_hold_gate.npz')
  for a,b in np.loadtxt(k+'_hold.txt',dtype='i8'):
   a,b=(a-o)*1e-9,(b-o)*1e-9
   row=dict(case=k,enter=a,leave=b)
   if k in ['fault','sim_closed']:
    dt=np.diff(ts);v=np.linalg.norm(np.diff(gt[:,:2],axis=0),axis=1)/dt
    mask=(ts[:-1]>=a)&(ts[1:]<=b)
    row.update(max_gt_speed=v[mask].max(),gt_path_m=(v[mask]*dt[mask]).sum(),gt_over_1cms_s=dt[mask&(v>.01)].sum())
   rows.append(row)
 save('QUALIFICATION',rows)
 rows=[]
 for name in ['l7_hold','l7_wrong','zero/l7_zero','zero/l7_zerooff']:
  for i in [0,1]:
   x=np.load(name+'_pub%d.npz'%i);t=(x['h']-O['l7'])*1e-9;m=(t>=952.627)&(t<=971.804);p=x['x'][m,:2]
   rows.append(dict(arm=name,slot=i,n=m.sum(),last=t[m][-1],net=np.linalg.norm(p[-1]-p[0]),last_package=t[-1]))
 save('COUNTEREXAMPLES',rows)
def native():
 from mcap.reader import make_reader
 import struct
 d=collections.defaultdict(list)
 for p in [Path('closed/ros_smoke/bag'),Path('review_normal_75_26/bag')]:
  if not (p/"metadata.yaml").exists():continue
  with open(next(p.glob('*.mcap')),'rb') as f:
   for s,c,m in make_reader(f,validate_crcs=True).iter_messages():
    key=p.parent.name+c.topic
    if c.topic in ['/A/shadow/D','/A/odom','/A/shadow/D_checked']:
     a,b=struct.unpack_from('<iI',m.data,4);t=(a*10**9+b-O['sim_closed'])*1e-9
     d[key].append([t,*struct.unpack_from('<2d',m.data,36)])
    else:d[key].append(0)
 out={}
 for key,x in d.items():
  row=dict(n=len(x))
  if isinstance(x[0],list):
   x=np.array(x);t=x[:,0];sel=(t>=76.54)&(t<=97.54);p=x[sel,1:];n=axis(np.interp(76.54,ts,gy))[1]
   if len(p):row.update(first=t.min(),last=t.max(),platform_n=len(p),platform_ptp_mm=np.ptp(p@n)*1e3,xy_rms_mm=rms(p-interp(t[sel],ts,gt[:,:2],.15))*1e3,max_gap_ms=np.diff(t[sel]).max()*1e3)
  out[key]=row
 Path('NATIVE.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':merge();native()
