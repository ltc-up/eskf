#!/usr/bin/env python3
"""Compare production-cap Source arms with prior frozen 69-frame no-cap results."""
import csv, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

E1 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10')
NM6 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11')
NM7 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm7_motion_2026-12-11')

def read(p):
    with p.open(newline='') as f: return list(csv.DictReader(f))
def wrap(a): return (a + np.pi) % (2*np.pi) - np.pi

def evaluate(rows, gt):
    out=[]
    for r in rows:
        g=gt[int(r['frame'])]
        p=np.array([float(r['final_'+a]) for a in 'xyz'])
        pg=np.array([float(g['gt_'+a]) for a in 'xyz'])
        q=Rotation.from_quat([float(r['final_q'+a]) for a in 'xyzw'])
        qg=Rotation.from_quat([float(g['gt_q'+a]) for a in 'xyzw'])
        head=qg.apply([1,0,0])[:2]; head/=np.linalg.norm(head)
        lat=np.array([-head[1],head[0]])
        d=(p-pg)[:2]; dyaw=(qg.inv()*q).as_euler('xyz')[2]
        out.append({**r,'window':int(g['window']),'lateral_m':float(d@lat),
                    'longitudinal_m':float(d@head),'xy_m':float(np.linalg.norm(d)),
                    'yaw_deg':float(np.degrees(wrap(dyaw)))})
    return out

def main():
    root=Path(sys.argv[1]); gt={int(r['frame']):r for r in read(E1/'analysis/gt_pairs.csv')}
    cap=evaluate(read(root/'source_cap_align_69.csv'),gt)
    old=read(NM6/'full_align.csv')+read(NM7/'source_remaining_align.csv')
    old=evaluate(old,gt)
    old={ (int(r['frame']),r['arm']):r for r in old }
    cand_map={'source08':'archive08','source04_cap':'voxel04_cap','source02_cap':'voxel02_cap'}
    rows=[]
    for c in cap:
        arm=cand_map[c['arm']]; frame=int(c['frame']); base=old[(frame,'archive08')]
        candidate={**c,'arm':arm}
        paired={k:float(base[k])-float(candidate[k]) for k in ('lateral_m','longitudinal_m','xy_m','yaw_deg')}
        paired['abs_lateral_m']=abs(float(base['lateral_m']))-abs(float(candidate['lateral_m']))
        paired['abs_yaw_deg']=abs(float(base['yaw_deg']))-abs(float(candidate['yaw_deg']))
        candidate.update({'baseline_'+k:base[k] for k in ('lateral_m','longitudinal_m','xy_m','yaw_deg','total_ms','source_n')})
        candidate.update({'improvement_'+k:v for k,v in paired.items()})
        rows.append(candidate)
    with (root/'source_cap_eval_69.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    summaries={}
    for arm in ['archive08','voxel04_cap','voxel02_cap']:
        g=[r for r in rows if r['arm']==arm]
        summaries[arm]={'frames':len(g),'converged':sum(int(r['converged']) for r in g),
          'source_points_p50':float(np.median([int(r['source_n']) for r in g])),
          'source_points_max':max(int(r['source_n']) for r in g)}
        for k in ['lateral_m','longitudinal_m','xy_m','yaw_deg','align_ms','total_frontend_ms']:
            v=np.abs(np.array([float(r[k]) for r in g])) if k in ['lateral_m','longitudinal_m','xy_m','yaw_deg'] else np.array([float(r[k]) for r in g])
            summaries[arm][k+'_median_abs_or_ms']=float(np.median(v)); summaries[arm][k+'_p95_or_ms']=float(np.percentile(v,95)); summaries[arm][k+'_p99_or_ms']=float(np.percentile(v,99)); summaries[arm][k+'_max_or_ms']=float(np.max(v))
        if arm!='archive08':
            for key in ['abs_lateral_m','xy_m','abs_yaw_deg']:
                d=np.array([float(r['improvement_'+key]) for r in g])
                summaries[arm]['delta_'+key]={'median_improvement':float(np.median(d)),'positive_frames':int((d>0).sum()),'negative_frames':int((d<0).sum()),'at_least_5cm':int((d>=.05).sum()) if key!='abs_yaw_deg' else None}
        bywin={}
        for w in sorted(set(int(r['window']) for r in g)):
            ww=[r for r in g if int(r['window'])==w]
            if arm=='archive08': bywin[str(w)]={'frames':len(ww)}
            else:
                d=np.array([float(r['improvement_abs_lateral_m']) for r in ww])
                bywin[str(w)]={'frames':len(ww),'median_abs_lateral_improvement_m':float(np.median(d)),'positive_frames':int((d>0).sum()),'negative_frames':int((d<0).sum()),'at_least_5cm':int((d>=.05).sum())}
        summaries[arm]['by_window']=bywin
    out={'status':'VALID_POSITIVE' if any(summaries[a]['delta_abs_lateral_m']['at_least_5cm'] for a in ['voxel04_cap','voxel02_cap']) else 'VALID_NEGATIVE_OR_SMALL_SIGNAL','arms':summaries,'note':'Framewise paired screening only; seven short windows, not continuous 20 Hz qualification. Baseline no-cap rows are reused from NM6/NM7; candidate outputs share frozen source/map/seed/GT. Full frontend budget includes crop, voxel, cap, map target setup, and align.'}
    (root/'source_cap_eval_69.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2))
if __name__=='__main__':main()
