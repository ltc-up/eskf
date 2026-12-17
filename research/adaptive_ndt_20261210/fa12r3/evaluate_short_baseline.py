#!/usr/bin/env python3
"""Score FA12-R2 Map-A archive using true state and scan Headers."""
import argparse, bisect, csv, json, math, struct, sys
from pathlib import Path
import numpy as np
from mcap.reader import make_reader

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "fa11/evaluation"))
from summarize_transfer import load_gt, gt_at, qrot, qyaw, wrap

LEVER = np.array([1.465, -.172, .353])

def rows(path):
    with path.open(newline="") as stream: return list(csv.DictReader(stream))

def metrics(values):
    v=np.asarray(values,dtype=float)
    return dict(n=len(v), signed_mean=float(v.mean()), abs_p50=float(np.median(abs(v))),
                abs_p95=float(np.percentile(abs(v),95)), abs_max=float(max(abs(v))),
                rmse=float(np.sqrt(np.mean(v*v))))

def score(t,p,yaw,gt):
    g,q=gt_at(t,gt); a=qyaw(q); d=p-g
    gp,_=gt_at(t-10_000_000,gt); gn,_=gt_at(t+10_000_000,gt)
    _,qp=gt_at(t-100_000_000,gt); _,qn=gt_at(t+100_000_000,gt)
    distance=float(np.linalg.norm((gn-gp)[:2]))
    speed=distance/.02
    curvature=abs(wrap(qyaw(qn)-qyaw(qp)))/max(.2*speed,1e-9)
    scene=('stationary' if speed<.5 else 'launch' if speed<5 else
           'high_speed_bend' if speed>=25 and curvature>=.005 else
           'high_speed_straight' if speed>=25 else 'other_motion')
    return dict(t=t,xy=float(np.linalg.norm(d[:2])),long=float(d[0]*math.cos(a)+d[1]*math.sin(a)),
                lat=float(-d[0]*math.sin(a)+d[1]*math.cos(a)),
                yaw=None if yaw is None else math.degrees(wrap(yaw-a)),
                speed=speed,curvature=curvature,scene=scene)

def raw_headers(folder):
    files=list(folder.glob('*.mcap'))
    if len(files)!=1: raise ValueError('expected one prepared MCAP')
    out=[]
    with files[0].open('rb') as stream:
        for schema,_,message in make_reader(stream).iter_messages(topics=['/sensor/lidar_front/points']):
            if schema.name!='sensor_msgs/msg/PointCloud2': raise ValueError(schema.name)
            s,n=struct.unpack_from('<iI',message.data,4); out.append(s*10**9+n)
    if not out or len(out)!=len(set(out)): raise ValueError('raw front Header duplicate or missing')
    return sorted(out)

def nearest(stamps,t):
    i=bisect.bisect_left(stamps,t)
    return min((stamps[j]-t for j in (i-1,i) if 0<=j<len(stamps)),key=abs)

def main():
    ap=argparse.ArgumentParser()
    for name in ('runs','gt','historical','out'): ap.add_argument('--'+name,type=Path,required=True)
    a=ap.parse_args(); gt=load_gt(a.gt); raw=raw_headers(a.runs/'prepared_barrier_input')
    run_rows=[]; results=[]
    for index in range(1,4):
        folder=a.runs/f'run_{index:02d}'
        states=rows(folder/'state_trace.csv'); events=[r for r in rows(folder/'event_trace.csv') if r['source']=='LIDAR']
        seeds=sorted(rows(folder/'seed_trace.csv'),key=lambda r:int(r['state_header_ns']))
        seed_stamps=[int(r['state_header_ns']) for r in seeds]
        state=[]; match=[]
        for r in states:
            q=np.array([float(r[k]) for k in ('qx','qy','qz','qw')]); p=np.array([float(r[k]) for k in ('px','py','pz')])-qrot(q)@LEVER
            state.append(score(int(r['state_header_ns']),p,qyaw(q),gt))
        for r in events:
            if r['accepted']!='1': continue
            t=int(r['event_stamp_ns']); match_position=np.array([float(r[k]) for k in ('m0','m1','m2')])
            # Eigen's eulerAngles(2,1,0) has a pi-shifted branch. Resolve it
            # using the causal ESKF seed, never the GT. Flag remote seeds.
            i=bisect.bisect_left(seed_stamps,t)
            j=min((j for j in (i-1,i) if 0<=j<len(seeds)),key=lambda j:abs(seed_stamps[j]-t))
            seed_q=np.array([float(seeds[j][k]) for k in ('qx','qy','qz','qw')])
            seed_yaw=qyaw(seed_q); branch=float(r['m3'])
            yaw=min((branch,branch+math.pi,branch-math.pi),key=lambda candidate:abs(wrap(candidate-seed_yaw)))
            match.append(score(t,match_position,yaw,gt))
        deltas=np.array([nearest(raw,int(r['event_stamp_ns'])) for r in events]); arms={}
        for name,data in [('state',state),('match',match)]:
            arms[name]={k:metrics([r[k] for r in data]) for k in ('xy','long','lat')}
            arms[name]['yaw']=metrics([r['yaw'] for r in data])
            arms[name]['scenes']={scene:{k:metrics([r[k] for r in data if r['scene']==scene])
                                               for k in ('xy','long','lat','yaw')}
                                  for scene in sorted({r['scene'] for r in data})}
            arms[name]['long_vs_speed_slope_s']=float(np.polyfit([r['speed'] for r in data],[r['long'] for r in data],1)[0])
        results.append(dict(run=index,state_rows=len(state),lidar_events=len(events),lidar_accepted=len(match),
            raw_front_to_eskf_ns=dict(within_1us=int(sum(abs(deltas)<=1000)),median=float(np.median(deltas)),
                                      abs_p95=float(np.percentile(abs(deltas),95)),abs_max=int(max(abs(deltas))),
                                      plus_50ms_matches=int(sum(abs(nearest(raw,int(r['event_stamp_ns'])-50_000_000))<=1000 for r in events))),
            metrics=arms))
        run_rows.append(dict(state=state,match=match))
    historical=rows(a.historical); low=min(r['t'] for r in run_rows[0]['match']); high=max(r['t'] for r in run_rows[0]['match'])
    historical=[r for r in historical if low<=int(r['header_ns'])<=high and r['ndt_match_valid']=='True']
    old={k:metrics([float(r['ndt_'+k+'_error_'+unit]) for r in historical]) for k,unit in [('xy','m'),('lateral','m'),('longitudinal','m'),('yaw','deg')]}
    cross={}
    for arm in ('state','match'):
        tables=[{r['t']:r for r in run[arm]} for run in run_rows]; common=set.intersection(*(set(x) for x in tables))
        cross[arm]=dict(common_headers=len(common),max_xy_error_difference_m=[max(abs(tables[i][t]['xy']-tables[0][t]['xy']) for t in common) for i in (1,2)])
    output=dict(gt=str(a.gt),imu_in_base_m=LEVER.tolist(),runs=results,cross_run=cross,historical_same_time=dict(count=len(historical),metrics=old),
                ndt_yaw='DIAGNOSTIC: branch-dependent Eigen Euler yaw resolved against nearest causal ESKF seed; full NDT quaternion absent')
    a.out.parent.mkdir(parents=True,exist_ok=True); a.out.write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps(dict(current_match_rmse=[r['metrics']['match']['xy']['rmse'] for r in results],historical_match_rmse=old['xy']['rmse']),indent=2))
if __name__=='__main__': main()
