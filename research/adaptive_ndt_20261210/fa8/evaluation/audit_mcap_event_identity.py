#!/usr/bin/env python3
"""Cross-check FA7-R scored NDT rows and event innovation export against MCAP diagnostics."""
import csv,json,math
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BASE=Path('/media/ltc/新加卷/autoeagle')
RUN=BASE/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2'
MCAP=RUN/'output/output_0.mcap'
EVENTS=RUN/'events.csv'
SCORED=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/sim1_ndt_header_scored.csv'
OUT=BASE/'eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16'
TOPIC='/localization/eskf/lidar_observation'

def readcsv(p):
 with Path(p).open(newline='') as f:return list(csv.DictReader(f))
def main():
 events={int(r['observation_id']):r for r in readcsv(EVENTS) if r['source']=='LIDAR'}
 scored=readcsv(SCORED)
 reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(MCAP),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 tmap={x.name:x.type for x in reader.get_all_topics_and_types()};
 if TOPIC not in tmap:raise RuntimeError('raw innovation diagnostic topic missing')
 cls=get_message(tmap[TOPIC]);reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
 obs={}; nmsg=0
 while reader.has_next():
  _,payload,_=reader.read_next();msg=deserialize_message(payload,cls)
  for status in msg.status:
   if status.name!='eskf_localizer/lidar_observation':continue
   kv={x.key:x.value for x in status.values}
   if 'observation_id' not in kv or 'raw_innovation' not in kv:continue
   oid=int(kv['observation_id']);v=[float(x) for x in kv['raw_innovation'].split()]
   obs[oid]={'event_id':int(kv['event_id']),'header_ns':int(kv['header_ns']),
             'innovation':v,'residual_axes':kv.get('residual_axes','')}
   nmsg+=1
 rows=[]
 for oid,e in sorted(events.items()):
  d=obs.get(oid);sr=next((x for x in scored if int(x['observation_id'])==oid),None)
  if not d:rows.append({'observation_id':oid,'event_id':e['event_id'],'events_row':True,'mcap_diagnostic':False,'scored_row':sr is not None});continue
  raw=[float(e[f'innovation{i}']) for i in range(6)]
  rows.append({'observation_id':oid,'event_id':int(e['event_id']),'mcap_event_id':d['event_id'],'events_header_ns':int(e['event_stamp_ns']),'mcap_header_ns':d['header_ns'],
    'header_match':int(e['event_stamp_ns'])==d['header_ns'],'event_id_match':int(e['event_id'])==d['event_id'],
    'innovation_max_abs_delta':max(abs(a-b) for a,b in zip(raw,d['innovation'])),'mcap_residual_axes':d['residual_axes'],
    'events_csv_prior_state_semantics':'innovation is raw map position delta + right-body attitude rotvec',
    'scored_header_match':sr is not None and int(sr['header_ns'])==d['header_ns'],'scored_row':sr is not None})
 OUT.mkdir(parents=True,exist_ok=True)
 with (OUT/'prior_event_mcap_audit.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
 matched=[r for r in rows if 'innovation_max_abs_delta' in r]
 result={'events_lidar_rows':len(events),'scored_rows':len(scored),'mcap_lidar_diagnostic_statuses':nmsg,'mcap_unique_observation_ids':len(obs),
  'exact_event_id_header_matches':sum(r.get('event_id_match',False) and r.get('header_match',False) for r in matched),
  'scored_event_header_matches':sum(r.get('scored_header_match',False) for r in matched),
  'innovation_max_abs_delta':max([r['innovation_max_abs_delta'] for r in matched],default=None),
  'innovation_p99_abs_delta':float(__import__('numpy').percentile([r['innovation_max_abs_delta'] for r in matched],99)) if matched else None,
  'duplicate_event_observation_ids':len(events)-len(set(events)),
  'duplicate_mcap_observation_ids':len(obs)-len(set(obs)),
  'mcap_diagnostic_type':tmap[TOPIC],
  'prior_reconstruction_equation':'p_prior = p_match - innovation[0:3]; R_prior = R_match * Exp(-innovation[3:6])',
  'raw_residual_axes_values':sorted({d['residual_axes'] for d in obs.values()}),
  'seed_semantics':'The full-SIM-1 seed table is a nearest Header query to configured /localization/eskf/seed_odom; it is not the exact E1 consumed-Seed record.'}
 (OUT/'qualification_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
 print(json.dumps(result,indent=2))
if __name__=='__main__':main()
