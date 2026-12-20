import collections, csv, json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String

def stats(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return dict(zip(('p50','p95','p99','max'), map(float,np.percentile(x,[50,95,99,100])))) if len(x) else {}

def timing(stamps):
    unique = np.unique(stamps)
    span = (unique[-1]-unique[0])*1e-9 if len(unique)>1 else 0
    return dict(n=len(stamps), unique=len(unique), duplicates=len(stamps)-len(unique),
                backwards=int(np.sum(np.diff(stamps)<0)), first=int(unique[0]), last=int(unique[-1]),
                hz=(len(unique)-1)/span if span else None, interval_ms=stats(np.diff(unique)*1e-6))

types = {'/localization/ndt_pose':PoseWithCovarianceStamped,
         '/localization/eskf/prediction':PoseStamped,
         '/localization/eskf/seed_odom':Odometry,
         '/localization/pose_twist_fusion_filter/kinematic_state':Odometry,
         '/eskf_state':String, '/diagnostics':DiagnosticArray}
stamps=collections.defaultdict(list)
states=[]
ages=[]
sources={}
last_diag={}
history=open('health.jsonl','w')
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri='ndt_capture',storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
while reader.has_next():
    topic,data,record=reader.read_next()
    msg=deserialize_message(data,types[topic])
    if topic=='/eskf_state':
        if not states or states[-1][1]!=msg.data:
            states.append((record,msg.data))
        continue
    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
    if topic=='/diagnostics':
        last_diag={s.name:{'message':s.message,**{kv.key:kv.value for kv in s.values}} for s in msg.status}
        history.write(json.dumps([stamp,record,last_diag])+'\n')
        overall=last_diag.get('eskf_localizer/state',{})
        age=overall.get('odometry_age_s','unpublished')
        if age!='unpublished':
            ages.append(float(age)*1000)
        src=last_diag.get('eskf_localizer/sensor_health',{})
        key=str((src.get('imu_source'),src.get('vx_source'),src.get('vy_valid')))
        sources[key]=sources.get(key,0)+1
        continue
    stamps[topic].append(stamp)
events=[r for r in csv.DictReader(open('event_trace.csv')) if r['source']=='LIDAR']
profile=list(csv.DictReader(next(Path('ndt_logs').glob('*.csv')).open()))
events_by_stamp=collections.defaultdict(list)
for e in events:
    events_by_stamp[int(e['event_stamp_ns'])].append(e['measurement_fused'])
published=set(stamps['/localization/ndt_pose'])
outcomes_all=collections.Counter()
outcomes_bad=collections.Counter()
for p in profile:
    h=int(p['sensor_stamp_ns'])
    key=(p['converged'],p['success'],p['measurement_valid'],h in published,tuple(events_by_stamp[h]))
    outcomes_all[str(key)]+=1
    if p['converged']!='1' or p['success']!='1':
        outcomes_bad[str(key)]+=1
seed=[int(r['state_header_ns']) for r in csv.DictReader(open('seed_trace.csv'))]
result=dict(topics={k:timing(v) for k,v in stamps.items()}, internal_seed=timing(seed),
            states=states, source_diagnostic_samples=sources, latest_diagnostics=last_diag, odometry_age_ms=stats(ages),
            ndt_profile_n=len(profile), matching_ms=stats([float(r['matching_total_ms']) for r in profile]),
            queue_drop_max=max(int(r['queue_drop_total']) for r in profile),
            seed_sources=dict(collections.Counter(r['seed_source'] for r in profile)),
            seed_age_ms=stats([float(r['seed_dt_ms']) for r in profile]),
            lidar_event_fused=dict(collections.Counter((r['measurement_fused'] or 'unknown') for r in events)),
            lidar_reasons=dict(collections.Counter(r['measurement_reason'] for r in events)),
            ndt_outcomes_by_header=dict(outcomes_all), ndt_nonconverged_or_failed=dict(outcomes_bad))
Path('runtime.json').write_text(json.dumps(result,indent=2)+'\n')
