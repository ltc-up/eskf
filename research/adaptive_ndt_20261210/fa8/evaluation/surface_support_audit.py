#!/usr/bin/env python3
"""Compare raw-map and 0.8 m ROI local planes on the same fixed physical support."""
import csv,hashlib,json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1/historical_audit'))
from udf_field_impl_snapshot import read_pcd_xyz
BASE=Path('/media/ltc/新加卷/autoeagle'); OUT=BASE/'eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16'
E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt'
RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
FRAME_IDS=[843,938,1170,1439,1911]
RADIUS=1.5; RAW_MIN=20; ROI_MIN=8; PLANARITY_MAX=.04; LINE_RATIO_MIN=.10; RMS_MAX=.15; LAYER_RANGE_MAX=.30; COMPAT_ANGLE_DEG=15.0

def rows(p):
 with Path(p).open(newline='') as f:return list(csv.DictReader(f))
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def pcd_memmap(path):
 with Path(path).open('rb') as f:
  off=0
  while True:
   line=f.readline();off+=len(line)
   if line.startswith(b'DATA '):
    if line.strip()!=b'DATA binary':raise ValueError('raw PCD must be binary')
    break
  header=Path(path).read_bytes()[:off].decode('ascii')
 fields=next(x.split()[1:] for x in header.splitlines() if x.startswith('FIELDS ')); sizes=list(map(int,next(x.split()[1:] for x in header.splitlines() if x.startswith('SIZE '))));types=next(x.split()[1:] for x in header.splitlines() if x.startswith('TYPE '));counts=list(map(int,next(x.split()[1:] for x in header.splitlines() if x.startswith('COUNT '))))
 dtype=[]
 for nm,sz,ty,c in zip(fields,sizes,types,counts):
  code={('F',4):'<f4',('F',8):'<f8',('U',1):'u1',('U',2):'<u2',('U',4):'<u4',('I',1):'i1',('I',2):'<i2',('I',4):'<i4'}[(ty,sz)];dtype.append((nm,code,(c,)) if c>1 else (nm,code))
 n=int(next(x.split()[1] for x in header.splitlines() if x.startswith('POINTS ')))
 return np.memmap(path,mode='r',dtype=np.dtype(dtype),offset=off,shape=(n,))
def fit(pts,min_n):
 if len(pts)<min_n:return None,'too_few'
 c=pts.mean(0);z=pts-c;ev,V=np.linalg.eigh((z.T@z)/len(pts));ev=np.maximum(ev,0);sm=max(ev.sum(),1e-15)
 if ev[0]/sm>PLANARITY_MAX:return None,'not_planar'
 if ev[2]<=1e-12 or ev[1]/ev[2]<LINE_RATIO_MIN:return None,'line_or_point'
 n=V[:,0]
 # Canonical deterministic sign: dominant normal axis positive.
 k=int(np.argmax(np.abs(n)))
 if n[k]<0:n=-n
 proj=z@n;span=float(np.percentile(proj,99)-np.percentile(proj,1));rms=float(np.sqrt(ev[0]))
 if rms>RMS_MAX:return None,'rough_or_mixed'
 if span>LAYER_RANGE_MAX:return None,'multilayer_or_mixed'
 return {'centroid':c,'normal':n,'eval':ev,'rms':rms,'planarity':float(ev[0]/sm),'line_ratio':float(ev[1]/max(ev[2],1e-15)),'normal_span_p98':span,'n':len(pts)},'valid'
def main():
 OUT.mkdir(parents=True,exist_ok=True);cap=rows(E1/'capture/capture_index_precise.csv');gt={int(r['frame']):r for r in rows(E1.parent/'analysis/gt_pairs.csv')}
 raw=pcd_memmap(RAW);records=[];summaries=[]
 for fid in FRAME_IDS:
  c=next(x for x in cap if int(x['physical_frame_id'])==fid);g=gt[fid];src=read_pcd_xyz(c['source_file']);q=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);t=np.array([float(g['gt_'+k]) for k in 'xyz']);world=src@q.as_matrix().T+t
  roi=read_pcd_xyz(c['map_file']);roi_tree=cKDTree(roi)
  lo=world.min(0)-RADIUS;hi=world.max(0)+RADIUS
  # Memmap scan/crop only this frozen window; map stays read-only.
  mask=np.all((raw['x']>=lo[0])&(raw['x']<=hi[0])&(raw['y']>=lo[1])&(raw['y']<=hi[1])&(raw['z']>=lo[2])&(raw['z']<=hi[2]),axis=0) if False else None
  m=(raw['x']>=lo[0])&(raw['x']<=hi[0])&(raw['y']>=lo[1])&(raw['y']<=hi[1])&(raw['z']>=lo[2])&(raw['z']<=hi[2])
  raw_local=np.column_stack((raw['x'][m],raw['y'][m],raw['z'][m])).astype(np.float64);raw_tree=cKDTree(raw_local)
  # Same NDT-resolution voxel means from this exact frozen ROI; diagnostic only.
  vox={}
  ij=np.floor(roi/1.5).astype(np.int64)
  for key,p in zip(map(tuple,ij),roi):vox.setdefault(key,[]).append(p)
  vmeans={k:np.mean(v,axis=0) for k,v in vox.items()}
  counts={'source_queries':len(world),'raw_fit_valid':0,'roi_fit_valid':0,'both_fit_valid':0,'normal_compatible':0,'plane_compatible':0}
  for si,x in enumerate(world):
   ir=raw_tree.query_ball_point(x,RADIUS);ii=roi_tree.query_ball_point(x,RADIUS)
   rp=raw_local[ir];ip=roi[ii]
   fr,sr=fit(rp,RAW_MIN);fi,si_status=fit(ip,ROI_MIN)
   if fr:counts['raw_fit_valid']+=1
   if fi:counts['roi_fit_valid']+=1
   row={'physical_frame_id':fid,'event_id':int(c['event_id']),'header_ns':int(c['header_ns']),'window':int(g['window']),'source_index':si,'source_count':len(world),'support_radius_m':RADIUS,'raw_neighbor_count':len(rp),'roi_neighbor_count':len(ip),'raw_fit_status':sr,'roi_fit_status':si_status,'raw_fit_valid':bool(fr),'roi_fit_valid':bool(fi),'same_origin_not_oracle':True}
   if fr:
    row.update({'raw_surface_residual_m':float(fr['normal']@(x-fr['centroid'])),'raw_normal_x':float(fr['normal'][0]),'raw_normal_y':float(fr['normal'][1]),'raw_normal_z':float(fr['normal'][2]),'raw_planarity_ratio':fr['planarity'],'raw_plane_rms_m':fr['rms'],'raw_normal_span_p98_m':fr['normal_span_p98'],'raw_tangent_lambda1_lambda2':fr['line_ratio']})
    key=tuple(np.floor(x/1.5).astype(int));gm=vmeans.get(key)
    row['gaussian_voxel_key_1p5m']=';'.join(map(str,key));row['gaussian_mean_available']=gm is not None
    if gm is not None:row['gaussian_mean_signed_offset_to_raw_plane_m']=float(fr['normal']@(gm-fr['centroid']))
   if fi:
    row.update({'roi_plane_residual_m':float(fi['normal']@(x-fi['centroid'])),'roi_normal_x':float(fi['normal'][0]),'roi_normal_y':float(fi['normal'][1]),'roi_normal_z':float(fi['normal'][2]),'roi_planarity_ratio':fi['planarity'],'roi_plane_rms_m':fi['rms'],'roi_normal_span_p98_m':fi['normal_span_p98'],'roi_tangent_lambda1_lambda2':fi['line_ratio']})
   if fr and fi:
    counts['both_fit_valid']+=1;dot=float(np.clip(fr['normal']@fi['normal'],-1,1));ang=float(np.degrees(np.arccos(abs(dot))));
    if dot<0:fi['normal']=-fi['normal']
    offset=float(fr['normal']@(fi['centroid']-fr['centroid']));row.update({'raw_roi_normal_angle_deg':ang,'roi_minus_raw_surface_offset_m':offset,'roi_signed_residual_on_raw_normal_m':float(fr['normal']@(x-fi['centroid'])),'roi_raw_plane_offset_abs_m':abs(offset)})
    compat=ang<=COMPAT_ANGLE_DEG and abs(offset)<=.30
    row['normal_compatible']=compat
    if compat:counts['normal_compatible']+=1
    # Tightness of both fitted planes and local physical support are already gate-checked.
    if compat:counts['plane_compatible']+=1
   else:row['normal_compatible']=False
   records.append(row)
  # Summaries use all source points as the coverage denominator, never only the pass subset.
  def stat(k, subset):
   a=np.asarray([float(r[k]) for r in subset if r.get(k) not in (None,'') and np.isfinite(float(r[k]))])
   return {'n':len(a),'p50':float(np.median(a)) if len(a) else None,'p95_abs':float(np.percentile(np.abs(a),95)) if len(a) else None,'signed_mean':float(np.mean(a)) if len(a) else None}
  frs=[r for r in records if int(r['physical_frame_id'])==fid]
  summaries.append({'physical_frame_id':fid,'event_id':int(c['event_id']),'window':int(g['window']),'header_ns':int(c['header_ns']),'source_points':len(world),'raw_map_points_global':int(len(raw)),'raw_local_crop_points':len(raw_local),'roi_points_global':len(roi),'support_radius_m':RADIUS,'raw_fit_valid_count':counts['raw_fit_valid'],'roi_fit_valid_count':counts['roi_fit_valid'],'both_fit_valid_count':counts['both_fit_valid'],'normal_compatible_count':counts['normal_compatible'],'plane_compatible_count':counts['plane_compatible'],'raw_fit_coverage_all_source':counts['raw_fit_valid']/len(world),'roi_fit_coverage_all_source':counts['roi_fit_valid']/len(world),'both_fit_coverage_all_source':counts['both_fit_valid']/len(world),'compatible_coverage_all_source':counts['plane_compatible']/len(world),
    'raw_source_signed_plane_residual_all_valid':stat('raw_surface_residual_m',[r for r in frs if r['raw_fit_valid']]),
    'roi_raw_reference_signed_residual_compatible':stat('roi_signed_residual_on_raw_normal_m',[r for r in frs if r['normal_compatible']]),
    'roi_minus_raw_surface_offset_compatible':stat('roi_minus_raw_surface_offset_m',[r for r in frs if r['normal_compatible']]),
    'normal_angle_compatible':stat('raw_roi_normal_angle_deg',[r for r in frs if r['normal_compatible']]),
    'raw_plane_rms':stat('raw_plane_rms_m',[r for r in frs if r['raw_fit_valid']]),
    'roi_plane_rms':stat('roi_plane_rms_m',[r for r in frs if r['roi_fit_valid']]),
    'gaussian_mean_offset_raw_plane':stat('gaussian_mean_signed_offset_to_raw_plane_m',[r for r in frs if r.get('gaussian_mean_available')]),
    'pairing_definition':'same 1.5m Euclidean support ball around each exact-Header GT-transformed Source point; raw plane and ROI plane independently fit; deterministic canonical normal sign; same-origin only'})
  print('frame',fid,'coverage',counts,'offset',summaries[-1]['roi_minus_raw_surface_offset_compatible'],flush=True)
 with (OUT/'surface_support_audit.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in records for k in r)));w.writeheader();w.writerows(records)
 (OUT/'surface_support_audit_summary.json').write_text(json.dumps({'status':'VALID_SAME_ORIGIN_GEOMETRY_EXPRESSION_AUDIT','raw_map':str(RAW),'raw_sha256':sha(RAW),'global_raw_points':int(len(raw)),'neighborhood':{'radius_m':RADIUS,'raw_min_points':RAW_MIN,'roi_min_points':ROI_MIN,'planarity_ratio_max':PLANARITY_MAX,'line_ratio_min':LINE_RATIO_MIN,'plane_rms_max_m':RMS_MAX,'normal_span_p98_max_m':LAYER_RANGE_MAX,'normal_compatibility_max_deg':COMPAT_ANGLE_DEG},'frames':summaries,'limitations':['raw map and ROI are the same map lineage, not independent truth','Source is transformed by same-header GT for offline geometry evaluation only','fixed 1.5m support is an expression audit and not a tuned online estimator','plane-compatible coverage does not mean all Source is a surface correspondence']},indent=2,allow_nan=False)+'\n')
 print('wrote',len(records),'Source queries')
if __name__=='__main__':main()
