"""Evaluate recorded independent ROS Seed–NDT runs on their original headers."""
from score import *
import struct,json
from mcap.reader import make_reader
from collections import defaultdict,Counter
rows=[];coverage=[];window=[]
for k in ['sim_closed','fault']:
 bag=Path(f'closed_v3_{k}/ros_full/bag')
 if not (bag/'metadata.yaml').exists():raise RuntimeError(f'incomplete bag {bag}')
 data=defaultdict(list)
 topics=['/A/odom','/A/odom_smooth','/A/shadow/D','/A/shadow/C20','/A/seed_odom','/A/ndt_pose','/A/shadow/D_health']
 for file in sorted(bag.glob('*.mcap')):
  with file.open('rb') as f:
   for _,c,m in make_reader(f,validate_crcs=True).iter_messages(topics=topics):
    sec,ns=struct.unpack_from('<iI',m.data,4);h=sec*10**9+ns
    p=list(struct.unpack_from('<7d',m.data,36)) if len(m.data)==716 and c.topic in topics[:5] else []
    data[c.topic].append((h,m.log_time,p))
 for topic,rs in data.items():
  h=np.array([r[0] for r in rs],dtype='i8');t=(h-O[k])*1e-9
  coverage.append(dict(case=k,topic=topic,n=len(h),first_s=t.min(),last_s=t.max(),max_header_gap_ms=np.diff(h).max()*1e-6 if len(h)>1 else 0,
   negative_header_steps=int(np.sum(np.diff(h)<0))))
  if topic not in topics[:5] or not rs[0][2]:continue
  p=np.array([r[2] for r in rs])[:,:2];g=interp(t,ts,gt[:,:2],.15);ang=interp(t,ts,gy,.15)
  e=p-g;ok=np.isfinite(e).all(1);u=np.column_stack([np.cos(ang),np.sin(ang)]);n=np.column_stack([-np.sin(ang),np.cos(ang)])
  for a,b in [(0,412),(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(335.745,342),(378.47,411.44)]:
   m=ok&(t>=a)&(t<=b)
   if m.sum()<2:continue
   lat=np.sum(e[m]*n[m],axis=1);lon=np.sum(e[m]*u[m],axis=1)
   window.append(dict(case=k,topic=topic,start=a,end=b,n=m.sum(),xy_rms_mm=rms(e[m])*1000,lat_error_ptp_mm=np.ptp(lat)*1000,
    lon_error_ptp_mm=np.ptp(lon)*1000,max_xy_mm=np.linalg.norm(e[m],axis=1).max()*1000))
save('CLOSED_COVERAGE',coverage);save('CLOSED_COMPARISON',window)
