#!/usr/bin/env python3
"""Compare completed A/R1/R5 start-line Loop8 runs against a shared reference."""
import csv, json
from pathlib import Path
import numpy as np

ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9p2_closed_loop_2026-12-05')
AN=ROOT/'analysis'
BASE=1791995938851263474
CANDS=['A_startline_full_loop8_after_reboot','R1_startline_full_loop8_after_reboot','R5_startline_full_loop8_after_reboot']
NAMES=['A','R1','R5']

def stats(a):
    a=np.asarray(a,dtype=float); a=a[np.isfinite(a)]
    if not len(a): return {'n':0}
    return {'n':int(len(a)),'mean':float(np.mean(a)),'p50':float(np.percentile(a,50)),
            'p95':float(np.percentile(a,95)),'p99':float(np.percentile(a,99)),
            'max':float(np.max(a))}

ref=np.genfromtxt(AN/'R1_startline_full_loop8_after_reboot/production_reference.csv',delimiter=',',names=True)
rt=ref['header_ns'].astype(np.int64); rp=np.c_[ref['x'],ref['y'],ref['z']].astype(float)
per={}; one_sec={}
for name,folder in zip(NAMES,CANDS):
    d=AN/folder
    a=np.genfromtxt(d/'A_odometry.csv',delimiter=',',names=True,dtype=None,encoding=None)
    t=a['header_ns'].astype(np.int64); p=np.c_[a['x'],a['y'],a['z']].astype(float)
    v=np.c_[a['vx'],a['vy']].astype(float); speed=np.linalg.norm(v,axis=1)
    sec=(t-BASE)/1e9
    idx=np.clip(np.searchsorted(rt,t),1,len(rt)-1)
    near=np.where(np.abs(rt[idx-1]-t)<np.abs(rt[idx]-t),idx-1,idx)
    err=np.linalg.norm(p[:,:2]-rp[near,:2],axis=1)
    groups={}
    for lo,hi in [(0,10),(10,20),(20,25),(25,30),(30,100)]:
        m=(speed>=lo)&(speed<hi)
        groups[f'{lo}_{hi}mps']={'duration_s':float(m.sum()*0.01),'xy_error_m':stats(err[m])}
    windows={}
    for lo,hi in [(0,60),(1090,1160),(1130,1180),(1800,2400),(2300,2400),(2400,2468)]:
        m=(sec>=lo)&(sec<hi)
        windows[f'{lo}_{hi}s']={'xy_error_m':stats(err[m]),'speed_mps':stats(speed[m])}
    # Per-second aggregates for PlotJuggler-adjacent offline comparison.
    bins=[]
    for s in np.arange(np.floor(sec[0]),np.ceil(sec[-1]),1.):
        m=(sec>=s)&(sec<s+1)
        if m.any(): bins.append((s,float(np.median(speed[m])),float(np.median(err[m])),float(np.percentile(err[m],95)),float(np.max(err[m]))))
    one_sec[name]=bins
    life=json.loads((d/'A_lifecycle_summary.json').read_text())
    obs=np.genfromtxt(d/'A_lidar_observations.csv',delimiter=',',names=True,dtype=None,encoding=None)
    robust=obs['reason']=='ACCEPT_ROBUST_INFLATION'
    invalid=np.char.startswith(obs['reason'].astype(str),'INVALID')
    per[name]={'lifecycle':{k:life[k] for k in ['output_odom_count','seed_count','match_count','observation_diagnostic_count','unique_match_id_count','duplicate_match_ids','duplicate_diagnostic_ids','unmatched_match_ids','unmatched_diagnostic_ids','paired_by_id','header_mismatch_count','acceptance_reason_counts','quality_counts','backend_counts','state_message_counts','state_transitions','output_speed_mps','output_dt_ms','output_step_m_10ms']},
        'reference_comparison':json.loads((d/'A_reference_comparison.json').read_text()),
        'speed_bands':groups,'time_windows':windows,
        'robust_updates':{'count':int(np.sum(robust)),'invalid_count':int(np.sum(invalid)),
            'multiplier':stats(obs['inflation_multiplier'][robust]),
            'actual_Rxx_over_base_Rxx':stats(obs['update_R_xx'][robust]/obs['base_R_xx'][robust]),
            'nis_after_update':stats(obs['nis'][robust]),
            'innovation_xy_norm_m':stats(np.hypot(obs['innov_x'][robust],obs['innov_y'][robust])),
            'events_sec':((obs['header_ns'][robust].astype(np.int64)-BASE)/1e9).tolist()}}

out=AN/'candidate_comparison.json';out.write_text(json.dumps(per,indent=2,ensure_ascii=False)+'\n')
with (AN/'candidate_1s_comparison.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['candidate','bag_sec','speed_p50_mps','xy_error_p50_m','xy_error_p95_m','xy_error_max_m'])
    for name,bins in one_sec.items():
        for row in bins:w.writerow([name,*row])
print(out)
for name,x in per.items():
 print('\n'+name)
 print('xy all:',x['reference_comparison']['xy_disagreement_m'])
 print('high speed >=25:',x['speed_bands']['25_30mps'],x['speed_bands']['30_100mps'])
 print('historical 1130-1180:',x['time_windows']['1130_1180s'])
 print('lifecycle:',x['lifecycle']['acceptance_reason_counts'],'robust:',x['robust_updates'])
