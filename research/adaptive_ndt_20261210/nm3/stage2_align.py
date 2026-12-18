#!/usr/bin/env python3
"""NM3 Stage2 fixed-input PF0-reference and PF1b actual pose optimization."""
import argparse,csv,hashlib,json,time,sys
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from nm3_field import Field,objective,pose_points
DT=np.dtype([('key','<i4',(3,)),('n','<i4'),('mean','<f8',(3,)),('cov','<f8',(3,3))])
IDX={
 'T8':Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv'),
 'E1':Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'),
}

def sha(path):
 h=hashlib.sha256()
 with open(path,'rb') as f:
  for b in iter(lambda:f.read(2**20),b''):h.update(b)
 return h.hexdigest()

def field(path):
 with open(path,'rb') as f:n=int(np.fromfile(f,dtype='<u8',count=1)[0]);a=np.fromfile(f,dtype=DT,count=n)
 if len(a)!=n:raise ValueError('bad Gaussian dump')
 return Field(a['key'],a['mean'],a['cov'],a['n'])

def source(path):
 with open(path,'rb') as f:
  while True:
   s=f.readline().decode('ascii').strip()
   if s.startswith('POINTS '):n=int(s.split()[1])
   if s=='DATA binary':break
  a=np.fromfile(f,dtype='<f4',count=n*4).reshape(n,4)
 return a[:,:3].astype(np.float64)

def run_one(data,mode,gauss_path):
 u=source(data['source_file']);f=field(gauss_path)
 seed_t=np.array([float(data['seed_'+a]) for a in 'xyz'])
 q=np.array([float(data['seed_q'+a]) for a in 'xyzw']);seed_euler=Rotation.from_quat(q).as_euler('xyz')
 start=np.zeros(6);trace=[];counts=dict(nfev=0);start_wall=time.perf_counter()
 def fg(delta):
  v,g=objective(delta,u,f,seed_euler,seed_t,mode);counts['nfev']+=1
  if not np.isfinite(v) or not np.all(np.isfinite(g)):raise FloatingPointError('objective')
  return v,g
 def callback(delta):
  v,g,st=objective(delta,u,f,seed_euler,seed_t,mode,True)
  trace.append(dict(iteration=len(trace)+1,delta=[float(z) for z in delta],loss=float(v),gradient_norm=float(np.linalg.norm(g)),stats=st))
 res=minimize(fg,start,method='L-BFGS-B',jac=True,bounds=[(-2.,2.)]*3+[(-.10,.10)]*3,
              options=dict(maxiter=35,ftol=1e-10,gtol=1e-5,maxls=20),callback=callback)
 ms=(time.perf_counter()-start_wall)*1000
 xf,_,R=pose_points(u[:1],seed_euler,seed_t,res.x)
 final_t=seed_t+res.x[:3];final_q=Rotation.from_matrix(R).as_quat()
 v,g,st=objective(res.x,u,f,seed_euler,seed_t,mode,True)
 result=dict(dataset=data['dataset'],frame=int(data['physical_frame_id']),header_ns=int(data['header_ns']),mode=mode,
  source_n=len(u),gaussian_n=len(f.mean),initial_loss=float(fg(np.zeros(6))[0]),final_loss=float(v),gradient_norm=float(np.linalg.norm(g)),
  iterations=int(res.nit),function_evals=int(counts['nfev']),optimizer_success=bool(res.success),optimizer_status=int(res.status),optimizer_message=str(res.message),
  finite=bool(np.all(np.isfinite(res.x)) and np.isfinite(v)),time_ms=ms,delta=[float(z) for z in res.x],
  t=[float(z) for z in final_t],q=[float(z) for z in final_q],stats=st,trace=trace)
 return result

ap=argparse.ArgumentParser();ap.add_argument('root',type=Path);ap.add_argument('stage',choices=['2a','2b']);args=ap.parse_args()
manifest=json.loads((args.root/'manifest.json').read_text())
ids={'2a':{'T8':[1011,1055,1099]},'2b':{'T8':[1015,1025,1035,1045,1055,1065,1075,1085],'E1':[470,475,838,843,929,934,1431,1911]}}[args.stage]
allow={(x['role'],x['path']):x['sha256'] for x in manifest['inputs']}
allrows=[]
for dataset,frames in ids.items():
 indexed={int(r['physical_frame_id']):r for r in csv.DictReader(IDX[dataset].open())}
 for frame in frames:
  data=dict(indexed[frame]);data['dataset']=dataset
  for k in ('source_file','map_file'):
   role=f'{dataset}_{frame}_{k}';p=data[k];expected=allow[(role,p)]
   if sha(p)!=expected:raise RuntimeError('frozen input sha mismatch '+p)
  gauss=args.root/'gaussians'/f'{dataset}_{frame}.bin'
  if not gauss.exists():raise FileNotFoundError(gauss)
  for mode in ('pf0','pf1b'):
   r=run_one(data,mode,gauss);allrows.append(r)
   with (args.root/'results'/f'stage{args.stage}_alignment.jsonl').open('a') as o:o.write(json.dumps(r)+'\n')
   print(args.stage,dataset,frame,mode,'success',r['optimizer_success'],'nit',r['iterations'],'ms',round(r['time_ms'],1),'loss',round(r['final_loss'],2),'supported',r['stats']['supported'],flush=True)
