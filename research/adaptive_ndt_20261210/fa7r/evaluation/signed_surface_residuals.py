#!/usr/bin/env python3
"""Same-origin map surface comparison at selected exact-Header SIM-1 frames."""
import csv,hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1')]
from historical_audit import udf_field_impl_snapshot as pcd
BASE=Path('/media/ltc/新加卷/autoeagle'); OUT=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15'
E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt'; RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
FRAME_IDS=[843,1170,1911,938,1439]
def rows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rs):
 if rs:
  with p.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rs for k in r)));w.writeheader();w.writerows(rs)
def sha(p):
 p=Path(p)
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def plane_query(tree,pts,x,k=16,max_radius=.85):
 d,idx=tree.query(x,k=k,workers=1);d=np.atleast_1d(d);ids=np.atleast_1d(idx);ok=d<=max_radius
 if np.count_nonzero(ok)<8:return None
 q=pts[ids[ok]];c=q.mean(0);z=q-c;cov=z.T@z/max(1,len(q));ev,V=np.linalg.eigh(cov);n=V[:,0];quality=float(ev[0]/max(ev.sum(),1e-15));return {'centroid':c,'normal':n,'quality':quality,'residual_rms':float(np.sqrt(ev[0])),'n':len(q),'nearest_m':float(d[0]),'eigenvalues':ev}
def main():
 OUT.mkdir(parents=True,exist_ok=True);cap=rows(E1/'capture/capture_index_precise.csv');gt={int(r['frame']):r for r in rows(E1.parent/'analysis/gt_pairs.csv')};chosen=[]
 for fid in FRAME_IDS:
  c=next(x for x in cap if int(x['physical_frame_id'])==fid);g=gt[int(fid)];src=pcd.read_pcd_xyz(c['source_file']);R=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);t=np.array([float(g['gt_'+k]) for k in 'xyz']);world=src@R.as_matrix().T+t;chosen.append((fid,c,g,world))
 # Memory map the 40,161,958-point binary PCD and crop only the five required local volumes.
 with RAW.open('rb') as f:
  off=0
  while True:
   line=f.readline();off+=len(line)
   if line.startswith(b'DATA '):
    if line.strip()!=b'DATA binary':raise ValueError('unexpected PCD encoding')
    break
 raw=np.memmap(RAW,dtype='<f4',mode='r',offset=off,shape=(40161958,4))[:,:3]
 out=[]
 for fid,c,g,world in chosen:
  lo=world.min(0)-10.;hi=world.max(0)+10.;mask=np.all((raw>=lo)&(raw<=hi),axis=1);rpts=np.asarray(raw[mask],dtype=np.float64);roi=pcd.read_pcd_xyz(c['map_file']);roi=roi[np.all((roi>=lo)&(roi<=hi),axis=1)]
  if len(rpts)<100 or len(roi)<30:raise ValueError(f'not enough local points frame={fid}, raw={len(rpts)}, roi={len(roi)}')
  tr=cKDTree(rpts);ti=cKDTree(roi);drows=[]
  for x in world[::max(1,len(world)//5000)]:
   a=plane_query(tr,rpts,x);b=plane_query(ti,roi,x)
   if a is None or b is None:continue
   nr=a['normal'];nb=b['normal'];dot=float(np.dot(nr,nb));angle=float(np.degrees(np.arccos(np.clip(abs(dot),-1,1))))
   if dot<0:nb=-nb
   compatible=angle<=10.0 and a['quality']<=.03 and b['quality']<=.03 and a['residual_rms']<=.05 and b['residual_rms']<=.05
   d_raw=float(np.dot(nr,x-a['centroid']));d_roi=float(np.dot(nr,x-b['centroid']));plane_shift=float(np.dot(nr,b['centroid']-a['centroid']))
   drows.append({'raw_nn_m':a['nearest_m'],'roi_nn_m':b['nearest_m'],'raw_plane_residual_m':d_raw,'roi_plane_residual_on_raw_normal_m':d_roi,'roi_minus_raw_plane_offset_m':plane_shift,'normal_angle_deg':angle,'raw_plane_quality':a['quality'],'roi_plane_quality':b['quality'],'raw_plane_rms_m':a['residual_rms'],'roi_plane_rms_m':b['residual_rms'],'surface_compatible':compatible})
  good=[x for x in drows if x['surface_compatible']]
  if not good:raise ValueError(f'no compatible local planes frame={fid}')
  def stat(key):
   v=np.asarray([x[key] for x in good]);return {'median':float(np.median(v)),'p95_abs':float(np.percentile(np.abs(v),95)),'p95':float(np.percentile(v,95))}
  out.append({'frame':fid,'event_id':int(c['event_id']),'window':int(g['window']),'header_ns':int(c['header_ns']),'source_points':len(world),'evaluated_points':len(drows),'paired_reliable_surface_points':len(good),'paired_fraction':len(good)/max(1,len(drows)),'raw_map_total_points':40161958,'raw_local_points':len(rpts),'roi_points_full':len(pcd.read_pcd_xyz(c['map_file'])),'roi_points_local':len(roi),'raw_map_sha256':sha(RAW),'roi_sha256':sha(c['map_file']),'source_sha256':sha(c['source_file']),'gt_header_gap_ms':float(g['gt_gap_ms']),'raw_signed_source_to_surface_m':stat('raw_plane_residual_m'),'roi_signed_source_to_raw_normal_surface_m':stat('roi_plane_residual_on_raw_normal_m'),'roi_minus_raw_surface_offset_m':stat('roi_minus_raw_plane_offset_m'),'normal_angle_deg':stat('normal_angle_deg'),'raw_plane_rms_m':stat('raw_plane_rms_m'),'roi_plane_rms_m':stat('roi_plane_rms_m'),'density_sensitive_nn_difference_median':float(np.median([x['roi_nn_m']-x['raw_nn_m'] for x in drows])),'same_origin_not_oracle':True})
  for j,x in enumerate(drows):out[-1].setdefault('per_point',[]).append({'frame':fid,'sample_index':j,**x})
  print(fid,'paired',len(good),'raw/roi pts',len(rpts),len(roi),'offset',out[-1]['roi_minus_raw_surface_offset_m']['median'],flush=True)
 per=[]
 for f in out:per.extend(f.pop('per_point'))
 writecsv(OUT/'signed_surface_residuals.csv',per);(OUT/'signed_surface_residuals_summary.json').write_text(json.dumps({'status':'VALID_SAME_ORIGIN_SURFACE_EXPRESSION_DIAGNOSTIC','method':'fixed local PCA query: 16 nearest points, at least 8 within 0.85m; require eigenvalue planarity ratio<=0.03, RMS<=5cm, and raw/ROI normal agreement<=10deg','frames':out,'warning':'Raw and 0.8m ROI share one source map; this measures representation-induced fitted-plane differences only, not physical map truth. Surface pairing criteria and sparse-map coverage are reported.'},indent=2,allow_nan=False)+'\n')
 print('completed',len(out),'frames')
if __name__=='__main__':main()
