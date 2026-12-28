"""Read closed-loop bags, validate CRC, and preserve physical Header scoring."""
from pathlib import Path
import collections,struct,re
import numpy as np
from mcap.reader import make_reader
from audit import score,save,O
D=Path.cwd()
scores=[];coverage=[];delivery=[];observer=[];runtime=[]
topics=('/A/odom','/A/shadow/D','/A/shadow/D_checked','/A/seed_odom','/A/ndt_pose','/A/shadow/D_health','/A/shadow/D_checked_health','/flyeagle/a2rl/observer/ego_state','/flyeagle/a2rl/observer/ego_loc','/flyeagle/a2rl/observer/status')
pos_topics=('/A/odom','/A/shadow/D','/A/shadow/D_checked')
for k in ('sim_closed','fault'):
 path=D/f'closed_v3_{k}'/'ros_full';bags=sorted((path/'bag').glob('*.mcap'))
 assert bags and (path/'bag/metadata.yaml').exists()
 z=collections.defaultdict(list)
 for f in bags:
  with f.open('rb') as stream:
   for schema,c,m in make_reader(stream,validate_crcs=True).iter_messages():
    if c.topic not in topics:continue
    # ROS Header is first in Odometry, PoseWithCovarianceStamped, DiagnosticArray.
    # Custom Observer messages only count actual records; their first fields vary.
    h=None
    if c.topic.startswith('/A/'):
     s,ns=struct.unpack_from('<iI',m.data,4);h=s*10**9+ns
    q=struct.unpack_from('<2d',m.data,36) if c.topic in pos_topics and len(m.data)==716 else None
    z[c.topic].append((h,m.log_time,q,m.data if c.topic in pos_topics else None))
 for topic in topics:
  rows=z[topic];h=np.array([x[0] for x in rows if x[0] is not None],dtype='int64')
  hs=np.sort(np.unique(h));first=(hs[0]-O[k])*1e-9 if len(hs) else '';last=(hs[-1]-O[k])*1e-9 if len(hs) else ''
  coverage.append(dict(case=k,topic=topic,n=len(rows),unique_headers=len(hs) if len(h) else '',duplicate_headers=len(h)-len(hs) if len(h) else '',max_header_gap_ms=np.diff(hs).max()*1e-6 if len(hs)>1 else '',first=first,last=last))
  if topic in pos_topics and len(hs):
   xy={x[0]:x[2] for x in rows if x[2] is not None}
   h2=np.array(sorted(xy),dtype='int64');assert len(h2)==len(hs)
   scores.extend(score(k,topic,h2,np.array([xy[x] for x in h2])))
 raw={x[0]:x for x in z['/A/odom']};d={x[0]:x for x in z['/A/shadow/D']};checked={x[0]:x for x in z['/A/shadow/D_checked']}
 common=sorted(d.keys()&checked.keys())
 delivery.append(dict(case=k,raw=len(raw),d=len(d),checked=len(checked),paired=len(common),checked_without_raw=len(checked.keys()-raw.keys()),checked_without_d=len(checked.keys()-d.keys()),byte_identical=sum(d[h][3]==checked[h][3] for h in common),received_lag_max_ms=max(((checked[h][1]-d[h][1])*1e-6 for h in common),default=float('nan'))))
 log=(path/'observer.log').read_text(errors='replace');m=re.findall(r'ok (\d+) rejected (\d+)',log)
 observer.append(dict(case=k,observer_accepted=int(m[-1][0]) if m else '',observer_rejected=int(m[-1][1]) if m else '',actual_ego_state_messages=len(z['/flyeagle/a2rl/observer/ego_state']),actual_ego_loc_messages=len(z['/flyeagle/a2rl/observer/ego_loc']),observer_status_messages=len(z['/flyeagle/a2rl/observer/status'])))
 log=(D/f'closed_v3_{k}.log').read_text();get=lambda p: (re.search(p,log).group(1) if re.search(p,log) else '')
 eskf=(path/'A_eskf.log').read_text(errors='replace')
 age=[float(x) for x in re.findall(r'frontier_age_ms=([\d.]+)',eskf)]
 runtime.append(dict(case=k,elapsed=get(r'Elapsed \(wall clock\) time.*?: (.*)'),cpu=get(r'Percent of CPU this job got: (.*)'),max_rss_kib=get(r'Maximum resident set size \(kbytes\): (\d+)'),exit_status=get(r'Exit status: (\d+)'),frontier_age_sample_count=len(age),frontier_age_max_ms=max(age,default=float('nan')),lost_log_count=eskf.count('health LOST'),queue_drop_log_count=len(re.findall(r'QUEUE.*DROP|input_queue.*drop',eskf,re.I))))
for name,rows in [('RESTORED_CLOSED_SCORE',scores),('RESTORED_CLOSED_COVERAGE',coverage),('RESTORED_CLOSED_DELIVERY',delivery),('RESTORED_CLOSED_OBSERVER',observer),('RESTORED_CLOSED_RUNTIME',runtime)]:save(name,rows)
