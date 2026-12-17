#!/usr/bin/env python3
"""Evaluate paired Map-A/B real NDT→ESKF→Seed diagnostics at true Headers."""
import argparse, bisect, csv, json, math, re, sys
from collections import Counter
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'fa11/evaluation'))
from summarize_transfer import load_gt, gt_at, qrot, qyaw, wrap

LEVER=np.array([1.465,-.172,.353])
GATE_NS=1796629460668958976
END_NS=1796629540669686016
EPOCH=re.compile(r'FA12R3_NDT_OUTPUT map_epoch=(\d+) header_ns=(\d+) map_version=(\d+)')

def read(path):
    with path.open(newline='') as stream:return list(csv.DictReader(stream))

def write(path,records):
    if not records:raise ValueError(f'no rows for {path}')
    with path.open('w',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(records[0]));w.writeheader();w.writerows(records)

def stats(rows,key,absolute=True):
    v=np.asarray([float(r[key]) for r in rows]);a=abs(v) if absolute else v
    return dict(n=len(v),signed_mean=float(v.mean()),p50=float(np.median(a)),p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)),max=float(np.max(a)),rmse=float(np.sqrt(np.mean(v*v))))

def gt_scene(t,gt):
    dt=100_000_000;p0,q0=gt_at(t-dt,gt);p1,q1=gt_at(t+dt,gt)
    speed=float(np.linalg.norm((p1-p0)[:2])/.2)
    curvature=abs(wrap(qyaw(q1)-qyaw(q0)))/max(float(np.linalg.norm((p1-p0)[:2])),1e-9)
    scene=('stationary' if speed<.5 else 'launch' if speed<5 else
           'high_speed_bend' if speed>=25 and curvature>=.005 else
           'high_speed_straight' if speed>=25 else 'other_motion')
    return speed,curvature,scene

def annotated(t,p,yaw,gt,epoch,arm,kind,accepted=''):
    g,q=gt_at(t,gt);h=qyaw(q);d=p-g;speed,curv,scene=gt_scene(t,gt)
    return dict(arm=arm,kind=kind,header_ns=t,map_epoch=epoch,accepted=accepted,
                speed_mps=speed,curvature_inv_m=curv,scene=scene,
                err_xy_m=float(np.linalg.norm(d[:2])),
                err_longitudinal_m=float(d[0]*math.cos(h)+d[1]*math.sin(h)),
                err_lateral_m=float(-d[0]*math.sin(h)+d[1]*math.cos(h)),
                err_yaw_deg=math.degrees(wrap(yaw-h)),x=float(p[0]),y=float(p[1]),z=float(p[2]))

def parse_epoch(path):
    epoch={}
    for line in path.read_text(errors='replace').splitlines():
        m=EPOCH.search(line)
        if not m:continue
        e,t,v=map(int,m.groups())
        if t in epoch and epoch[t]!=(e,v):raise ValueError(f'conflicting map epochs {t}')
        epoch[t]=(e,v)
    return epoch

def score_arm(folder,arm,gt):
    epoch=parse_epoch(folder/'stack.log')
    seeds=sorted(read(folder/'seed_trace.csv'),key=lambda r:int(r['state_header_ns']))
    st=[int(r['state_header_ns']) for r in seeds]
    states=[];matches=[]
    for r in read(folder/'state_trace.csv'):
        t=int(r['state_header_ns'])
        if not GATE_NS<=t<=END_NS:continue
        q=np.array([float(r[k]) for k in ('qx','qy','qz','qw')]);p=np.array([float(r[k]) for k in ('px','py','pz')])-qrot(q)@LEVER
        states.append(annotated(t,p,qyaw(q),gt,-1,arm,'state'))
    events=[r for r in read(folder/'event_trace.csv') if r['source']=='LIDAR']
    for r in events:
        t=int(r['event_stamp_ns'])
        if not GATE_NS<=t<=END_NS:continue
        i=bisect.bisect_left(st,t)
        j=min((j for j in (i-1,i) if 0<=j<len(st)),key=lambda j:abs(st[j]-t))
        q=np.array([float(seeds[j][k]) for k in ('qx','qy','qz','qw')]);seed_yaw=qyaw(q)
        branch=float(r['m3']);yaw=min((branch,branch+math.pi,branch-math.pi),key=lambda x:abs(wrap(x-seed_yaw)))
        p=np.array([float(r[k]) for k in ('m0','m1','m2')]);e=epoch.get(t,(-1,-1))[0]
        matches.append(annotated(t,p,yaw,gt,e,arm,'match',r['accepted']))
    if len({r['header_ns'] for r in states})!=len(states) or len({r['header_ns'] for r in matches})!=len(matches):
        raise ValueError(f'duplicate physical Header in {arm}')
    if not states or not matches:raise ValueError(f'no heldout states or matches for {arm}')
    return states,matches,events,epoch

def summarize(records):
    keys=('err_xy_m','err_lateral_m','err_longitudinal_m','err_yaw_deg')
    return {key:stats(records,key) for key in keys}

def main():
    ap=argparse.ArgumentParser()
    for key in ('a','b','gt','out'):ap.add_argument('--'+key,type=Path,required=True)
    x=ap.parse_args();x.out.mkdir(parents=True,exist_ok=True);gt=load_gt(x.gt)
    arms={}
    for arm,folder in [('A',x.a),('B',x.b)]:
        states,matches,events,epoch=score_arm(folder,arm,gt)
        write(x.out/f'map_{arm.lower()}_state.csv',states)
        write(x.out/f'map_{arm.lower()}_match.csv',matches)
        arms[arm]=dict(state=states,match=matches,events=events,epoch=epoch)
    summary={'gt':str(x.gt),'validation_header_ns':[GATE_NS,END_NS],
             'state_trace_sampled_not_100hz':True,'mode':'DIAGNOSTIC_ONLY',
             'yaw_branch':'Eigen Euler yaw selected against nearest causal seed, never GT',
             'arms':{},'common':{}}
    for arm,data in arms.items():
        ep=data['epoch'];held=[(t,e) for t,(e,_) in ep.items() if GATE_NS<=t<=END_NS]
        summary['arms'][arm]=dict(state=summarize(data['state']),match_all=summarize(data['match']),
            match_accepted=summarize([r for r in data['match'] if r['accepted']=='1']),
            scenes={kind:{scene:summarize([r for r in data[kind] if r['scene']==scene])
                         for scene in sorted({r['scene'] for r in data[kind]})}
                    for kind in ('state','match')},
            heldout_epoch_counts=dict(Counter(e for _,e in held)),
            pre_gate_epoch1=sum(t<GATE_NS and e==1 for t,(e,_) in ep.items()),
            missing_epoch=sum(r['map_epoch']<0 for r in data['match']),
            lidar_accepted=sum(r['accepted']=='1' for r in data['match']),
            lidar_rejected=sum(r['accepted']!='1' for r in data['match']))
    for kind in ('state','match'):
        aa={r['header_ns']:r for r in arms['A'][kind]};bb={r['header_ns']:r for r in arms['B'][kind]};common=sorted(set(aa)&set(bb))
        pairs=[]
        for t in common:
            a,b=aa[t],bb[t]
            pairs.append(dict(header_ns=t,scene=a['scene'],a_epoch=a['map_epoch'],b_epoch=b['map_epoch'],
                a_xy_m=a['err_xy_m'],b_xy_m=b['err_xy_m'],xy_gain_m=a['err_xy_m']-b['err_xy_m'],
                a_lateral_m=a['err_lateral_m'],b_lateral_m=b['err_lateral_m'],
                lateral_gain_m=abs(a['err_lateral_m'])-abs(b['err_lateral_m']),
                a_longitudinal_m=a['err_longitudinal_m'],b_longitudinal_m=b['err_longitudinal_m'],
                a_yaw_deg=a['err_yaw_deg'],b_yaw_deg=b['err_yaw_deg']))
        if pairs:write(x.out/f'common_{kind}.csv',pairs)
        summary['common'][kind]=dict(n=len(pairs),a_only=len(aa)-len(common),b_only=len(bb)-len(common),
             paired_xy_gain=stats(pairs,'xy_gain_m',False) if pairs else None,
             paired_lateral_gain=stats(pairs,'lateral_gain_m',False) if pairs else None)
    (x.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({arm:{'state_xy_rmse':summary['arms'][arm]['state']['err_xy_m']['rmse'],
                           'match_xy_rmse':summary['arms'][arm]['match_accepted']['err_xy_m']['rmse'],
                           'epochs':summary['arms'][arm]['heldout_epoch_counts']} for arm in ('A','B')},indent=2))
if __name__=='__main__':main()
