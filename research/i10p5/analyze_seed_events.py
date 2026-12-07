#!/usr/bin/env python3
"""Join P5 trigger snapshots to exact-header LiDAR diagnostics and production reference."""
import argparse, csv, json, math
from bisect import bisect_left
from collections import Counter
from pathlib import Path

def read(path):
    with Path(path).open(newline='') as f: return list(csv.DictReader(f))
def interp(rows, ts, t, keys):
    j=bisect_left(ts,t)
    if j<=0: return {k:float(rows[0][k]) for k in keys}
    if j>=len(rows): return {k:float(rows[-1][k]) for k in keys}
    a,b=rows[j-1],rows[j];u=(t-ts[j-1])/(ts[j]-ts[j-1])
    return {k:float(a[k])*(1-u)+float(b[k])*u for k in keys}
def vec(s): return [float(x) for x in s.replace('[',' ').replace(']',' ').split()]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--archive',type=Path,required=True);ap.add_argument('--production',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--base-ns',type=int,default=1791995938851263474);a=ap.parse_args()
    run=a.archive/'replays/H1_calibrated_fixed_full_loop8_20261206';cap=read(run/'snapshots/capture_index.csv');diags=read(a.archive/'analysis/H1_full/lidar_observation.csv');prod=read(a.production);prod.sort(key=lambda x:int(x['header_ns']));ts=[int(x['header_ns']) for x in prod]
    db={int(x['header_ns']):x for x in diags if x['name'].endswith('lidar_observation')};triggers={}
    for r in cap:
        if r['trigger']=='1':triggers.setdefault(int(r['physical_frame_id']),r)
    out=[]
    for fid,c in sorted(triggers.items()):
        h=int(c['header_ns']);ps=interp(prod,ts,h,('x','y','z'));prseed=interp(prod,ts,int(c['seed_header_ns']),('x','y','z'));d=json.loads(db[h]['values_json']) if h in db else {}
        seed=[float(c[k]) for k in ('seed_x','seed_y','seed_z')];match=[float(c[k]) for k in ('match_x','match_y','match_z')];ref=[ps[k] for k in ('x','y','z')];refseed=[prseed[k] for k in ('x','y','z')]
        win=20_000_000;pa=interp(prod,ts,max(ts[0],h-win),('x','y'));pb=interp(prod,ts,min(ts[-1],h+win),('x','y'));dx=pb['x']-pa['x'];dy=pb['y']-pa['y'];nn=math.hypot(dx,dy);tx,ty=dx/nn,dy/nn
        innov=vec(d['raw_innovation']) if d.get('raw_innovation') else [];joseph=vec(d['header_joseph_dp_map']) if d.get('header_joseph_dp_map') else []
        speed_path=math.hypot(dx,dy)/(2*win*1e-9)
        out.append({'event_id':c['event_id'],'physical_frame_id':fid,'header_ns':h,'bag_offset_s':(h-a.base_ns)*1e-9,'reason':c['reason'],'seed_header_delta_ms':(int(c['seed_header_ns'])-h)*1e-6,'production_speed_mps':speed_path,'seed_x':seed[0],'seed_y':seed[1],'match_x':match[0],'match_y':match[1],'production_x':ref[0],'production_y':ref[1],'seed_to_match_xy_m':math.hypot(match[0]-seed[0],match[1]-seed[1]),'seed_to_production_xy_m':math.hypot(seed[0]-refseed[0],seed[1]-refseed[1]),'match_to_production_xy_m':math.hypot(match[0]-ref[0],match[1]-ref[1]),'correction_dot_toward_production_m2':(match[0]-seed[0])*(ref[0]-seed[0])+(match[1]-seed[1])*(ref[1]-seed[1]),'tangent_x':tx,'tangent_y':ty,'capture_translation_m':c['translation_correction_m'],'capture_rotation_deg':math.degrees(float(c['rotation_correction_rad'])),'valid':c['valid'],'converged':c['converged'],'decision':db[h]['message'] if h in db else 'MISSING_DIAGNOSTIC','acceptance_reason':d.get('acceptance_reason','missing'),'quality':d.get('quality','missing'),'raw_nis':d.get('raw_nis',''),'position_innovation_m':math.sqrt(sum(x*x for x in innov[:3])) if len(innov)>=3 else None,'attitude_innovation_rad':math.sqrt(sum(x*x for x in innov[3:6])) if len(innov)>=6 else None,'joseph_position_m':math.sqrt(sum(x*x for x in joseph[:3])) if len(joseph)>=3 else None,'map_version':c['map_version'],'map_points':c['map_points'],'map_hash_fnv64':c['map_hash_fnv64'],'roi_pcd':c['map_file'],'scan_cdr':c['scan_file']})
    a.out.mkdir(parents=True,exist_ok=True)
    with (a.out/'trigger_event_screening.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(out[0]));w.writeheader();w.writerows(out)
    summary={'trigger_frames_deduplicated':len(out),'unique_event_ids':len({r['event_id'] for r in out}),'decision_counts':dict(Counter(r['decision'] for r in out)),'max_trigger_joseph_position_m':max((r['joseph_position_m'] or 0 for r in out),default=0),'largest_seed_to_match_xy_m':max((r['seed_to_match_xy_m'] for r in out),default=0),'largest_seed_to_production_xy_m':max((r['seed_to_production_xy_m'] for r in out),default=0),'warning':'Production EKF is an engineering comparator only. Seed/reference disagreement does not establish an incorrect Seed or correct match.'}
    (a.out/'trigger_event_screening.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
