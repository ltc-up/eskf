#!/usr/bin/env python3
"""Pair same-input native NDT Map-A/Map-B runs and score by physical GT arc."""
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

def readcsv(p): return list(csv.DictReader(Path(p).open()))
def pct(a,q): return float(np.percentile(np.asarray(a,float),q)) if len(a) else None
def stats(a):
 a=np.asarray(a,float)
 return {'n':int(len(a)),'p50':float(np.median(a)) if len(a) else None,'p95':pct(a,95),'rmse':float(np.sqrt(np.mean(a*a))) if len(a) else None}
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--manifest',type=Path,required=True);ap.add_argument('--mapa',type=Path,required=True);ap.add_argument('--mapb',type=Path,required=True);ap.add_argument('--gt',type=Path,required=True);ap.add_argument('--outdir',type=Path,required=True);ap.add_argument('--bin-m',type=float,default=50.);a=ap.parse_args();a.outdir.mkdir(parents=True,exist_ok=True)
 man={r['label']:r for r in readcsv(a.manifest)};aa={r['label']:r for r in json.loads(a.mapa.read_text())};bb={r['label']:r for r in json.loads(a.mapb.read_text())};g=readcsv(a.gt);tn=np.asarray([int(r['header_ns']) for r in g],np.int64);pos=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in g]);rot=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in g]);slerp=Slerp(tn.astype(float),rot);dt=np.diff(tn)*1e-9;vel=np.diff(pos,axis=0)/dt[:,None];speed=np.linalg.norm(vel[:,:2],axis=1);course=np.unwrap(np.arctan2(vel[:,1],vel[:,0]));curv=np.diff(course)/(((speed[:-1]+speed[1:])*.5)*((dt[:-1]+dt[1:])*.5));curv_t=(tn[1:-1]+tn[2:])//2
 ds=np.linalg.norm(np.diff(pos[:,:2],axis=0),axis=1);arc=np.r_[0.,np.cumsum(ds)];srows=[]
 for k in sorted(set(aa)&set(bb)&set(man)):
  x,y=aa[k],bb[k];r=man[k]
  if not (x.get('converged_flag') and y.get('converged_flag') and x.get('iterations',0)>0 and y.get('iterations',0)>0 and x.get('coverage_fraction',0)>0 and y.get('coverage_fraction',0)>0):continue
  h=int(r['header_ns']);j=int(np.clip(np.searchsorted(tn,h),1,len(tn)-1));u=(h-tn[j-1])/(tn[j]-tn[j-1]);s=float(arc[j-1]*(1-u)+arc[j]*u);vi=int(np.clip(np.searchsorted(tn,h),1,len(tn)-1))-1;ci=int(np.clip(np.searchsorted(curv_t,h),0,len(curv_t)-1));v=float(speed[vi]);c=float(curv[ci]);e0=x['replay_error'];e1=y['replay_error'];md=x.get('replay_to_recorded_xy_m');srows.append({'label':k,'header_ns':h,'elapsed_s':(h-tn[0])*1e-9,'arc_m':s,'arc_bin':int(s//a.bin_m),'speed_mps':v,'curvature_inv_m':c,'mapA_converged':x.get('converged_flag'),'mapB_converged':y.get('converged_flag'),'mapA_support':x.get('coverage_fraction'),'mapB_support':y.get('coverage_fraction'),'mapA_xy':e0['xy_m'],'mapB_xy':e1['xy_m'],'xy_abs_gain_m':e0['xy_m']-e1['xy_m'],'mapA_lateral':e0['lateral_m'],'mapB_lateral':e1['lateral_m'],'lateral_abs_gain_m':abs(e0['lateral_m'])-abs(e1['lateral_m']),'lateral_signed_gain_m':abs(e0['lateral_m'])-abs(e1['lateral_m']),'mapA_longitudinal':e0['longitudinal_m'],'mapB_longitudinal':e1['longitudinal_m'],'longitudinal_abs_gain_m':abs(e0['longitudinal_m'])-abs(e1['longitudinal_m']),'mapA_yaw_abs_deg':abs(e0['yaw_deg']),'mapB_yaw_abs_deg':abs(e1['yaw_deg']),'yaw_abs_gain_deg':abs(e0['yaw_deg'])-abs(e1['yaw_deg']),'mapA_replay_to_recorded_xy_m':float(md) if md is not None else None,'mapA_iterations':x.get('iterations'),'mapB_iterations':y.get('iterations'),'mapA_score':x.get('score'),'mapB_score':y.get('score')})
 fields=list(srows[0]) if srows else ['label'];
 with (a.outdir/'paired_map_results.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(srows)
 groups=[]
 for name,mask in [('all',np.ones(len(srows),bool)),('speed_lt_15',np.array([z['speed_mps']<15 for z in srows])),('speed_15_25',np.array([15<=z['speed_mps']<25 for z in srows])),('speed_ge_25',np.array([z['speed_mps']>=25 for z in srows])),('curvature_ge_005',np.array([abs(z['curvature_inv_m'])>=.005 for z in srows])),('curvature_lt_005',np.array([abs(z['curvature_inv_m'])<.005 for z in srows]))]:
  rows=[z for z,m in zip(srows,mask) if m];groups.append({'group':name,'frames':len(rows),'mapA_xy':stats([z['mapA_xy'] for z in rows]),'mapB_xy':stats([z['mapB_xy'] for z in rows]),'xy_abs_gain_m':stats([z['xy_abs_gain_m'] for z in rows]),'mapA_lateral_abs':stats([abs(z['mapA_lateral']) for z in rows]),'mapB_lateral_abs':stats([abs(z['mapB_lateral']) for z in rows]),'lateral_abs_gain_m':stats([z['lateral_abs_gain_m'] for z in rows]),'mapA_yaw_abs_deg':stats([z['mapA_yaw_abs_deg'] for z in rows]),'mapB_yaw_abs_deg':stats([z['mapB_yaw_abs_deg'] for z in rows]),'yaw_abs_gain_deg':stats([z['yaw_abs_gain_deg'] for z in rows]),'xy_improved_frames':sum(z['xy_abs_gain_m']>0 for z in rows),'lateral_improved_frames':sum(z['lateral_abs_gain_m']>0 for z in rows),'xy_ge_5cm_better':sum(z['xy_abs_gain_m']>=.05 for z in rows),'xy_ge_5cm_worse':sum(z['xy_abs_gain_m']<=-.05 for z in rows)})
 with (a.outdir/'stratified_summary.json').open('w') as f:json.dump(groups,f,indent=2);f.write('\n')
 bins=[]
 for b in sorted(set(z['arc_bin'] for z in srows)):
  r=[z for z in srows if z['arc_bin']==b];bins.append({'arc_bin':b,'arc_center_m':(b+.5)*a.bin_m,'frames':len(r),'mapA_lateral_signed_m':float(np.median([z['mapA_lateral'] for z in r])),'mapB_lateral_signed_m':float(np.median([z['mapB_lateral'] for z in r])),'lateral_abs_gain_p50_m':float(np.median([z['lateral_abs_gain_m'] for z in r])),'xy_abs_gain_p50_m':float(np.median([z['xy_abs_gain_m'] for z in r])),'speed_p50_mps':float(np.median([z['speed_mps'] for z in r])),'curvature_abs_p50_inv_m':float(np.median(np.abs([z['curvature_inv_m'] for z in r])))})
 with (a.outdir/'physical_segment_summary.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(bins[0]) if bins else ['arc_bin']);w.writeheader();w.writerows(bins)
 print(json.dumps({'paired_frames':len(srows),'mapA_mapB_converged_all':sum(bool(z['mapA_converged']) and bool(z['mapB_converged']) for z in srows),'mapA_control_xy_difference_p50_m':stats([z['mapA_replay_to_recorded_xy_m'] for z in srows if z['mapA_replay_to_recorded_xy_m'] is not None]),'groups':groups},indent=2))
if __name__=='__main__':main()
