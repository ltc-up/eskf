#!/usr/bin/env python3
"""Recompute archived FA8-R ESKF NDT updates from event and shadow matrices."""
import argparse, csv, json
from pathlib import Path
import numpy as np

def read(path):
    with open(path,newline='') as f: return list(csv.DictReader(f))
def vec(s): return np.asarray([float(x) for x in s.split(';') if x!=''],float)
def mat(s,r,c):
    a=vec(s)
    if a.size!=r*c: raise ValueError(f'matrix has {a.size}, expected {r*c}')
    return a.reshape(r,c)
def main():
    p=argparse.ArgumentParser(); p.add_argument('--event-trace',required=True); p.add_argument('--shadow-events',required=True); p.add_argument('--out',required=True); a=p.parse_args()
    events=read(a.event_trace); shadows=read(a.shadow_events); shadow_by={int(r['event_id']):r for r in shadows if r.get('event_id','').isdigit()}
    output=[]
    for e in events:
        if e.get('source')!='LIDAR': continue
        eid=int(e['event_id']); s=shadow_by.get(eid); rec={'event_id':eid,'observation_id':e.get('observation_id'),'header_ns':int(e['event_stamp_ns']),
          'accepted':e.get('accepted')=='1','reason':e.get('reason'),'replayed':e.get('replayed')=='1',
          'frontier_before_ns':int(e['frontier_before_ns']),'frontier_after_ns':int(e['frontier_after_ns']),
          'frontier_dx_m':float(e['dx']),'frontier_dy_m':float(e['dy']),'frontier_dz_m':float(e['dz']),
          'frontier_dxy_m':float(np.hypot(float(e['dx']),float(e['dy']))),'innovation':e.get('innovation0','')+';'+e.get('innovation1','')+';'+e.get('innovation2','')+';'+e.get('innovation3','')+';'+e.get('innovation4','')+';'+e.get('innovation5',''),
          'nis':float(e['nis']) if e.get('nis') not in ('','nan') else None,'R_position_m2':float(e['R0']) if e.get('R0') else None}
        if s:
            try:
                H=mat(s['n0_H'],6,15); R=mat(s['n0_R'],6,6); S_logged=mat(s['n0_S'],6,6); K_logged=mat(s['n0_raw_K'],15,6)
                P=mat(s['n0_Pprior'],15,15); inn=vec(s['n0_innovation']); S_calc=H@P@H.T+R; K_calc=P@H.T@np.linalg.inv(S_calc)
                dx=K_calc@inn
                A=np.eye(15)-K_calc@H
                P_joseph=A@P@A.T+K_calc@R@K_calc.T
                P_logged_post=mat(s['n0_Ppost'],15,15) if s.get('n0_Ppost') else None
                rec.update({'Ppos_diag_m2':np.diag(P)[:3].tolist(),'H_shape':[int(x) for x in H.shape],
                  'Rpos_diag_m2':[float(R[i,i]) for i in range(3)],'gain_pos_diag':[float(K_calc[i,i]) for i in range(3)],
                  'gain_recomputed_max_abs_diff':float(np.max(np.abs(K_calc-K_logged))),
                  'S_recomputed_max_abs_diff':float(np.max(np.abs(S_calc-S_logged))),
                  'joseph_Ppos_diag_m2':np.diag(P_joseph)[:3].tolist(),
                  'joseph_P_min_eigenvalue':float(np.linalg.eigvalsh((P_joseph+P_joseph.T)/2).min()),
                  'logged_Ppost_available':P_logged_post is not None,
                  'joseph_vs_logged_Ppost_max_abs_diff':float(np.max(np.abs(P_joseph-P_logged_post))) if P_logged_post is not None else None,
                  'K_times_innovation_position_m':dx[:3].tolist(),
                  'K_times_innovation_yaw_rad':float(dx[6]) if dx.size>6 else None,
                  'logged_frontier_xyz_delta_m':[float(e['dx']),float(e['dy']),float(e['dz'])],
                  'Kdelta_vs_frontier_xyz_m':float(np.linalg.norm(dx[:3]-np.asarray([float(e['dx']),float(e['dy']),float(e['dz'])]))),
                  'matrix_recompute':'OK'})
            except Exception as ex: rec['matrix_recompute']='FAILED:'+str(ex)
        else: rec['matrix_recompute']='NO_SHADOW_MATRIX_RECORD'
        output.append(rec)
    out=Path(a.out); out.parent.mkdir(parents=True,exist_ok=True)
    fields=list(dict.fromkeys(k for r in output for k in r))
    with out.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(output)
    summary={'lidar_event_count':len(output),'accepted':sum(r['accepted'] for r in output),'replayed':sum(r['replayed'] for r in output),
      'matrix_recomputed':sum(r.get('matrix_recompute')=='OK' for r in output),'matrix_failed':sum(str(r.get('matrix_recompute','')).startswith('FAILED') for r in output),
      'first_10':output[:10],'first_lidar':output[0] if output else None,
      'gain_recompute_max_abs_diff':max((r.get('gain_recomputed_max_abs_diff',0) or 0 for r in output),default=None),
      'S_recompute_max_abs_diff':max((r.get('S_recomputed_max_abs_diff',0) or 0 for r in output),default=None),
      'first10_frontier_xy_m':[r['frontier_dxy_m'] for r in output[:10]],
      'first10_Kinnovation_xy_m':[float(np.linalg.norm(r['K_times_innovation_position_m'][:2])) if 'K_times_innovation_position_m' in r else None for r in output[:10]]}
    out.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))
if __name__=='__main__': main()
