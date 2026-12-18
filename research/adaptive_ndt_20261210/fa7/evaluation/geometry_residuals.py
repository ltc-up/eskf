#!/usr/bin/env python3
"""Compare GT-transformed frozen Source against same-origin raw map and 0.8m ROI."""
import csv,json,hashlib,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1')]
from historical_audit import udf_field_impl_snapshot as pcd
BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15';E1=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt';RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
FRAMES=[474,843,1170,1911]
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def main():
 manifest=json.load(open(E1/'manifest.json'));want=manifest['hashes'][str(RAW)];h=hashlib.sha256(RAW.read_bytes()).hexdigest()
 if h!=want:raise ValueError(f'raw map hash mismatch {h} != {want}')
 print('loading same-origin raw map',RAW,flush=True);raw=pcd.read_pcd_xyz(RAW);print('raw points',len(raw),flush=True)
 cap=rows(E1/'capture/capture_index_precise.csv');gt={int(x['header_ns']):x for x in rows(E1.parent/'analysis/gt_pairs.csv')}
 udfj=json.load(open(BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json'));udfmeta={x['map_sha256']:x for x in udfj['fields']}
 out=[]
 for f in FRAMES:
  c=next(x for x in cap if int(x['physical_frame_id'])==f);g=gt[int(c['header_ns'])];src=pcd.read_pcd_xyz(c['source_file']);R=Rotation.from_quat([float(g['gt_q'+k]) for k in 'xyzw']);t=np.array([float(g['gt_'+k]) for k in 'xyz']);world=src@R.as_matrix().T+t
  lo=world.min(0)-8.;hi=world.max(0)+8.;local=raw[np.all((raw>=lo)&(raw<=hi),axis=1)]
  roi=pcd.read_pcd_xyz(c['map_file']);traw=cKDTree(local);troi=cKDTree(roi)
  dr=traw.query(world,k=1,workers=1)[0];di=troi.query(world,k=1,workers=1)[0]
  # Support fraction and distance quantiles, all evaluated at exact same-Header GT.
  row={'frame':f,'window':int(g['window']),'header_ns':int(c['header_ns']),'source_points':len(src),'raw_map_points_total':len(raw),'raw_local_crop_points':len(local),'roi_points':len(roi),'raw_map_sha256':h,'roi_sha256':hashlib.sha256(Path(c['map_file']).read_bytes()).hexdigest(),'source_sha256':hashlib.sha256(Path(c['source_file']).read_bytes()).hexdigest(),'gt_header_gap_ms':float(g['gt_gap_ms'])}
  for name,d in [('raw',dr),('roi',di)]:
   for q in [50,90,95,99]:row[f'{name}_nn_p{q}_m']=float(np.percentile(d,q))
   for th in [.25,.5,1.,2.]:row[f'{name}_nn_lt_{str(th).replace(".","p")}_fraction']=float(np.mean(d<th))
  row['roi_minus_raw_nn_median_m']=float(np.median(di-dr));row['roi_minus_raw_nn_p95_m']=float(np.percentile(di-dr,95))
  # Overlay the exact archived UDF field where available.
  um=udfmeta.get(row['roi_sha256'])
  if um:
   from research.adaptive_ndt_20261210.fa7.evaluation.same_pose_objective_analysis import UDFField
   uf=UDFField(um);du,_,valid,_=uf.distance(world);row['udf_grid_valid_fraction']=float(valid.mean());row['udf_minus_roi_nn_median_m']=float(np.median(du-di));row['udf_minus_roi_nn_p95_abs_m']=float(np.percentile(np.abs(du-di),95))
  out.append(row);print(f, 'raw/roi med',row['raw_nn_p50_m'],row['roi_nn_p50_m'],'local',len(local),flush=True)
 with open(ARCH/'geometry_residuals.csv','w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in out for k in r)));w.writeheader();w.writerows(out)
 (ARCH/'geometry_residuals.json').write_text(json.dumps({'status':'VALID_DIAGNOSTIC_SAME_ORIGIN_MAP','raw_map_is_not_independent_oracle':True,'raw_map_sha256':h,'rows':out,'interpretation':'nearest-neighbour distances are density-sensitive and do not prove physical map bias; same-origin raw map versus frozen downsampled ROI isolates representation density only'},indent=2,allow_nan=False)+'\n')
 print('done',len(out))
if __name__=='__main__':main()
