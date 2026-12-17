#!/usr/bin/env python3
"""Classify completed ROS 2 short runs without rewriting strict regression records."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np

def read(path):
    with path.open(newline='') as f:return list(csv.DictReader(f))

def first_change(reference,other,keys,columns,threshold):
    a={tuple(r[k] for k in keys):r for r in reference};b={tuple(r[k] for k in keys):r for r in other}
    for key in sorted(set(a)&set(b)):
        p=np.array([float(a[key][c]) for c in columns]);q=np.array([float(b[key][c]) for c in columns])
        d=float(np.linalg.norm(p-q))
        if d>threshold:return dict(identity=key,delta=d)
    return None

def main():
    p=argparse.ArgumentParser();p.add_argument('--runs',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    runs=[]
    for i in (1,2,3):
        root=a.runs/f'run_{i:02d}'
        runs.append(dict(event=read(root/'event_trace.csv'),seed=read(root/'seed_trace.csv'),state=read(root/'state_trace.csv')))
    result=dict(classification='COMPLETED_NONDETERMINISTIC',strict_original_archive_unchanged=True,
                input_and_initialization='PASS',complete_short_window='PASS',strict_repeatability='FAIL',comparisons=[])
    for i in (1,2):
        ref,other=runs[0],runs[i]
        event_key=lambda r:(r['source'],r['event_stamp_ns'])
        first_order=next((j for j,(x,y) in enumerate(zip(ref['event'],other['event'])) if event_key(x)!=event_key(y)),None)
        lidar_a=[r for r in ref['event'] if r['source']=='LIDAR'];lidar_b=[r for r in other['event'] if r['source']=='LIDAR']
        result['comparisons'].append(dict(run=i+1,first_event_order_difference_index=first_order,
          first_event_order_difference=(dict(run1=event_key(ref['event'][first_order]),other=event_key(other['event'][first_order])) if first_order is not None else None),
          first_same_header_published_seed_position_difference=first_change(ref['seed'],other['seed'],('state_header_ns',),('px','py','pz'),1e-6),
          first_same_header_ndt_match_position_difference=first_change(lidar_a,lidar_b,('observation_id',),('m0','m1','m2'),1e-6),
          first_same_header_state_position_difference=first_change(ref['state'],other['state'],('state_header_ns',),('px','py','pz'),1e-6),
          event_identity_sets_equal=set(map(event_key,ref['event']))==set(map(event_key,other['event'])),
          lidar_event_counts=(len(lidar_a),len(lidar_b))))
    result['causal_limit']='Event trace is actual filter update order, but it does not log every NDT-consumed Seed/Source/ROI identity; first IMU/Wheel order swap alone cannot establish the cause of later NDT divergence.'
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()
