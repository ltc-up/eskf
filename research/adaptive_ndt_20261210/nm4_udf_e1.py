#!/usr/bin/env python3
"""NM4 independent E1-window UDF screen with frozen source/map/precise seed.
The UDF target and optimizer are reused unchanged from udf_t8_cached.py.
GT is loaded after all normal alignments and is never used for field construction.
"""
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).parent))
import udf_t8_cached as old
impl=old.impl
BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10')
CAP=BASE/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
GT=BASE/'analysis/gt_pairs.csv'
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm4_frontend_system_2026-12-11')
CACHE=OUT/'udf_e1_cache'
WINDOWS=(1,2,4,6) # selected from pre-existing GT speed/curvature; 3 independent bends and one high-speed straight

def readcsv(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def field_for(group):
 mapfile=Path(group[0]['map_file']);msha=sha(mapfile)
 world=[]
 for r in group:
  src=impl.read_pcd_xyz(r['source_file']);R=Rotation.from_quat([float(r['seed_q'+x]) for x in 'xyzw']).as_matrix();p=np.array([float(r['seed_'+x]) for x in 'xyz']);world.append(src@R.T+p)
 a=np.concatenate(world);h=.5;lo=np.floor((a.min(0)-[14,14,5])/h)*h;hi=np.ceil((a.max(0)+[14,14,5])/h)*h
 key=hashlib.sha256((msha+json.dumps([lo.tolist(),hi.tolist(),h,4.],separators=(',',':'))).encode()).hexdigest()
 data=CACHE/(key+'.npy');meta=CACHE/(key+'.json')
 if data.exists() and meta.exists():
  m=json.loads(meta.read_text());assert m['grid_sha256']==sha(data);build=0.
 else:
  t0=time.perf_counter();f=impl.UDF(impl.read_pcd_xyz(mapfile),lo,hi,h);build=(time.perf_counter()-t0)*1000
  np.save(data,f.grid,allow_pickle=False);m={'key':key,'map_file':str(mapfile),'map_sha256':msha,'grid_file':str(data),'grid_sha256':sha(data),'lo':lo.tolist(),'hi':f.hi.tolist(),'shape':f.shape.tolist(),'spacing':h,'dmax':4.,'build_ms':build,'definition':'unsigned Euclidean distance to exact frozen ROI .8m PCD points, float32 grid, trilinear, 4m truncation'};meta.write_text(json.dumps(m,indent=2))
 f=impl.UDF.__new__(impl.UDF);f.grid=np.load(data,mmap_mode='r',allow_pickle=False);f.shape=np.array(m['shape']);f.lo=np.array(m['lo']);f.hi=np.array(m['hi']);f.h=.5;f.dmax=4.
 return f,m,build

def err(p,q,g):
 gp=np.array([float(g['gt_'+x]) for x in 'xyz']);gr=Rotation.from_quat([float(g['gt_q'+x]) for x in 'xyzw']);d=p-gp;t=gr.apply([1,0,0])[:2];t=t/np.linalg.norm(t);l=np.array([-t[1],t[0]])
 return {'lat_m':float(d[:2]@l),'long_m':float(d[:2]@t),'xy_m':float(np.linalg.norm(d[:2])),'yaw_deg':float((q*gr.inv()).as_euler('xyz',degrees=True)[2])}
def agg(rows,field):
 z=np.array([abs(r[field]) if field!='xy_m' else r[field] for r in rows]);return {'n':len(z),'median':float(np.median(z)) if len(z) else None,'rmse':float(np.sqrt(np.mean(z*z))) if len(z) else None,'p95':float(np.percentile(z,95)) if len(z) else None}
def event_window(event_id):
 e=int(event_id)
 return (e-1)//10 if e<=50 else (5 if e<=59 else 6)

def run():
 OUT.mkdir(exist_ok=True,parents=True);CACHE.mkdir(exist_ok=True)
 cap=readcsv(CAP);assert len(cap)==69
 groups={}
 for r in cap:
  w=event_window(r['event_id'])
  if w in WINDOWS:groups.setdefault(r['map_hash_fnv64'],[]).append(r)
 fields={};metas=[]
 for k,group in groups.items():
  f,m,build=field_for(group);fields[k]=f;metas.append(m);print('CACHE',len(metas),'/',len(groups),k,'build_ms',round(build),flush=True)
 results=[]
 for r in cap:
  w=event_window(r['event_id'])
  if w not in WINDOWS:continue
  src=impl.read_pcd_xyz(r['source_file']);p=np.array([float(r['seed_'+x]) for x in 'xyz']);R=Rotation.from_quat([float(r['seed_q'+x]) for x in 'xyzw']).as_matrix();result=old.optimize(src,fields[r['map_hash_fnv64']],p,R)
  results.append({'window':w,'event_id':int(r['event_id']),'frame':int(r['physical_frame_id']),'header_ns':int(r['header_ns']),'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'seed_xyz':p.tolist(),'seed_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),'native_match_xyz':[float(r['match_'+x]) for x in 'xyz'],'native_match_qxyzw':[float(r['match_q'+x]) for x in 'xyzw'],**result})
  print('ALIGN',w,r['event_id'],result['success'],result['iterations'],round(result['align_wall_ms'],1),flush=True)
 # GT is read only after all optimization completed.
 bygt={int(x['header_ns']):x for x in readcsv(GT)};assert len(bygt)==69
 for x in results:
  g=bygt[x['header_ns']];x['speed_mps']=float(g['speed_mps']);x['curvature_inv_m']=float(g['curvature_inv_m']);x['gt_gap_ms']=float(g['gt_gap_ms']);x['udf_gt']=err(np.array(x['pose_xyz']),Rotation.from_quat(x['pose_qxyzw']),g);x['ndt_gt']=err(np.array(x['native_match_xyz']),Rotation.from_quat(x['native_match_qxyzw']),g);x['seed_gt']=err(np.array(x['seed_xyz']),Rotation.from_quat(x['seed_qxyzw']),g)
 (OUT/'udf_e1_normal_raw.json').write_text(json.dumps({'windows':WINDOWS,'fields':metas,'results':results,'gt_not_used_by_optimizer':True},indent=2))
 summary={}
 for w in WINDOWS:
  rows=[x for x in results if x['window']==w];good=[x for x in rows if x['success']]
  summary[w]={'n':len(rows),'success':len(good),'speed_mps_median':float(np.median([x['speed_mps'] for x in rows])),'curvature_inv_m_median':float(np.median([x['curvature_inv_m'] for x in rows])),'runtime_ms_p50_p95_max':[float(np.percentile([x['align_wall_ms'] for x in rows],q)) for q in [50,95,100]],'fail_reasons':{m:sum(x['message']==m for x in rows) for m in sorted(set(x['message'] for x in rows if not x['success']))}}
  for subset,rs in [('all',rows),('joint_success',good)]:
   summary[w][subset]={meth:{metric:agg([{k:v for k,v in x[meth+'_gt'].items()} for x in rs],metric) for metric in ['lat_m','long_m','xy_m','yaw_deg']} for meth in ['ndt','udf']}
   summary[w][subset]['paired_abs_lateral_gain_median_m']=float(np.median([abs(x['ndt_gt']['lat_m'])-abs(x['udf_gt']['lat_m']) for x in rs])) if rs else None
 (OUT/'udf_e1_normal_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':run()
