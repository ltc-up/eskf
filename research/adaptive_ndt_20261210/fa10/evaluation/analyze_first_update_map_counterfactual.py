#!/usr/bin/env python3
"""Compare frozen Map-A/B poses and replay the first ESKF update algebraically."""
import argparse, csv, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

def read_csv(p):
    with open(p, newline='') as f: return list(csv.DictReader(f))
def vec(s): return np.asarray([float(v) for v in s.split(';') if v], float)
def mat(s, r, c): return vec(s).reshape(r,c)
def gt_interp(rows, t):
    ts=np.asarray([int(r['header_ns']) for r in rows], np.int64)
    ps=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rows])
    qs=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
    if t<ts[0] or t>ts[-1]: raise ValueError('GT extrapolation')
    j=int(np.clip(np.searchsorted(ts,t),1,len(ts)-1)); u=(t-ts[j-1])/(ts[j]-ts[j-1])
    return ps[j-1]*(1-u)+ps[j]*u, Slerp(ts.astype(float),qs)([float(t)])[0]
def main():
    ap=argparse.ArgumentParser()
    for n in ('probes','manifest','gt','event-trace','shadow-events','outdir'): ap.add_argument('--'+n,required=True)
    a=ap.parse_args(); out=Path(a.outdir); out.mkdir(parents=True,exist_ok=True)
    probes=json.loads(Path(a.probes).read_text()); manifest=read_csv(a.manifest); gt=read_csv(a.gt)
    pmap={(r['label'],r['arm']):r for r in probes}
    byheader={int(r['header_ns']):r for r in manifest}
    rows=[]
    for m in manifest:
        t=int(m['header_ns']); label=m['label']; gp,gr=gt_interp(gt,t)
        arms={k:pmap.get((label,k)) for k in ('MapA','MapB')}
        if not all(arms.values()): continue
        poses={k:json.loads(v['final_pose']) if isinstance(v['final_pose'],str) else v['final_pose'] for k,v in arms.items()}
        err={}
        forward=gr.apply([1.,0.,0.]); forward[2]=0.; forward/=np.linalg.norm(forward); left=np.array([-forward[1],forward[0],0.])
        for k,p in poses.items():
            d=np.asarray(p['xyz'],float)-gp; q=Rotation.from_quat(p['qxyzw'])
            err[k]={'world_error_m':d.tolist(),'lateral_m':float(d@left),'longitudinal_m':float(d@forward),'xy_m':float(np.linalg.norm(d[:2])),'yaw_error_deg':float(np.degrees((gr.inv()*q).as_euler('xyz')[2]))}
        delta=np.asarray(poses['MapB']['xyz'])-np.asarray(poses['MapA']['xyz'])
        rows.append({'label':label,'header_ns':t,'observation_id':m.get('observation_id'),'status_A':arms['MapA'].get('status'),'status_B':arms['MapB'].get('status'),'MapA_error':err['MapA'],'MapB_error':err['MapB'],'B_minus_A_measurement_xyz_m':delta.tolist()})
    (out/'static_map_pose_errors.json').write_text(json.dumps(rows,indent=2)+'\n')
    # Exact event/matrix pairing for the first accepted LiDAR observation.
    events=[r for r in read_csv(a.event_trace) if r.get('source')=='LIDAR' and r.get('accepted')=='1']
    e=events[0]; eid=e['event_id']; s=next(r for r in read_csv(a.shadow_events) if r['event_id']==eid)
    H=mat(s['n0_H'],6,15); R=mat(s['n0_R'],6,6); P=mat(s['n0_Pprior'],15,15); inn=vec(s['n0_innovation']); S=H@P@H.T+R; K=P@H.T@np.linalg.inv(S)
    # Use the exact static frame at the same scan Header. The alternate map changes only
    # the measured translation here; orientation residual is intentionally held fixed.
    target=min(rows,key=lambda r:abs(r['header_ns']-int(e['event_stamp_ns'])))
    if abs(target['header_ns']-int(e['event_stamp_ns']))>1_000_000:
        raise ValueError('no static frozen source within 1 ms of first LiDAR Header')
    dxyz=np.asarray(target['B_minus_A_measurement_xyz_m'],float)
    innB=inn.copy(); innB[:3]+=dxyz
    dstate=K@np.r_[dxyz,np.zeros(3)]
    nisA=float(inn@np.linalg.solve(S,inn)); nisB=float(innB@np.linalg.solve(S,innB))
    cf={'event_id':int(eid),'observation_id':e.get('observation_id'),'header_ns':int(e['event_stamp_ns']),'paired_frozen_source_header_ns':target['header_ns'],'source_to_pose_header_delta_ns':target['header_ns']-int(e['event_stamp_ns']),'translation_only_mapB_substitution':True,
        'mapB_minus_mapA_translation_m':dxyz.tolist(),'mapA_innovation':inn.tolist(),'mapB_hypothetical_innovation':innB.tolist(),
        'mapA_NIS_recomputed':nisA,'mapB_translation_only_NIS':nisB,'gain_recomputed_max_abs_diff_logged':float(np.max(np.abs(K-mat(s['n0_raw_K'],15,6)))),
        'MapB_minus_MapA_predicted_state_increment_by_existing_gain':dstate.tolist(),'MapB_minus_MapA_predicted_xy_increment_m':float(np.linalg.norm(dstate[:2])),
        'MapA_logged_frontier_xy_delta_m':[float(e['dx']),float(e['dy'])],'MapA_K_times_innovation_xyz_m':(K@inn)[:3].tolist(),
        'limitation':'Counterfactual holds first-event P,H,R, seed and all later inputs fixed; it is not a nonlinear replay or closed-loop endpoint.'}
    (out/'first_update_map_counterfactual.json').write_text(json.dumps(cf,indent=2)+'\n')
    print(json.dumps({'frames':len(rows),'first_update':cf},indent=2))
if __name__=='__main__': main()
