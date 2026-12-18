#!/usr/bin/env python3
"""Compare exact native Gaussian dump and PF0-reference at frozen seed."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from nm3_field import Field,AMP,D2
ROOT=Path(sys.argv[1])
DT=np.dtype([('key','<i4',(3,)),('n','<i4'),('mean','<f8',(3,)),('cov','<f8',(3,3))])

def load_field(path):
 with open(path,'rb') as f:n=int(np.fromfile(f,dtype='<u8',count=1)[0]);a=np.fromfile(f,dtype=DT,count=n)
 assert len(a)==n
 return Field(a['key'],a['mean'],a['cov'],a['n'])

def load_source(path):
 with open(path,'rb') as f:
  while True:
   line=f.readline().decode('ascii').strip()
   if line.startswith('POINTS '):n=int(line.split()[1])
   if line=='DATA binary':break
  p=np.fromfile(f,dtype='<f4',count=n*4).reshape(n,4)
 return p[:,:3]

cap=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
rows={int(r['physical_frame_id']):r for r in csv.DictReader(cap.open())}
probes={x['frame']:x for x in json.loads((ROOT/'native_probe_stage2a.json').read_text())}
results=[]
for frame in (1011,1055,1099):
 r=rows[frame];p=probes[frame];f=load_field(Path(p['gaussian_file']));u=load_source(r['source_file'])
 q=np.array([float(r['seed_'+k]) for k in ('qx','qy','qz','qw')],dtype=np.float32);q=q/np.linalg.norm(q)
 R=Rotation.from_quat(q.astype(float)).as_matrix().astype(np.float32)
 t=np.array([float(r['seed_'+k]) for k in ('x','y','z')],dtype=np.float32)
 x=(u@R.T+t).astype(np.float32).astype(float)
 val,g,stats=f.score(x,'pf0')
 result=dict(frame=frame,gaussians=len(f.mean),native_score=p['score'],reference_score=val,score_abs_diff=val-p['score'],score_rel_diff=(val-p['score'])/p['score'],native_translation_gradient=p['gradient'][:3],reference_translation_gradient=np.sum(g,axis=0).tolist(),translation_gradient_diff=(np.sum(g,axis=0)-p['gradient'][:3]).tolist(),stats=stats,gauss_constants=dict(native_amp=-p['gauss_d1'],reference_amp=AMP,native_d2=p['gauss_d2'],reference_d2=D2),key_mismatch=p['key_mismatch'])
 results.append(result);print(json.dumps(result,indent=2))
(ROOT/'pf0_native_equivalence.json').write_text(json.dumps(results,indent=2)+'\n')
