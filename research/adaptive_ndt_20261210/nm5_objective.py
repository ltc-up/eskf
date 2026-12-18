#!/usr/bin/env python3
"""NM5 offline native-equivalent DIRECT7 score profiles; GT never selects an online association."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210/nm3');sys.path.insert(0,str(R))
from nm3_field import AMP,D2,Field
DT=np.dtype([('key','<i4',(3,)),('n','<i4'),('mean','<f8',(3,)),('cov','<f8',(3,3))])
def field(path):
 with open(path,'rb') as f:n=int(np.fromfile(f,dtype='<u8',count=1)[0]);a=np.fromfile(f,dtype=DT,count=n)
 return Field(a['key'],a['mean'],a['cov'],a['n'])
def source(path):
 with open(path,'rb') as f:
  while True:
   s=f.readline().decode('ascii').strip()
   if s.startswith('POINTS '):n=int(s.split()[1])
   if s=='DATA binary':break
  return np.fromfile(f,dtype='<f4',count=n*4).reshape(n,4)[:,:3].astype(float)
E=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10');N=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm3_continuous_probability_field_2026-12-11');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm5_accuracy_bias_2026-12-11')
def read(p):return list(csv.DictReader(open(p)))
def pose(row,key):return np.array([float(row[key+'_'+a]) for a in 'xyz']),Rotation.from_quat([float(row[key+'_q'+a]) for a in 'xyzw'])
def value(f,u,t,q,assoc=None):
 x=q.apply(u)+t;ix=f.neighbors(x,False) if assoc is None else assoc;good=ix>=0;safe=np.maximum(ix,0);d=x[:,None,:]-f.mean[safe];maha=np.einsum('nki,nkij,nkj->nk',d,f.inv[safe],d,optimize=True);weights=AMP*np.exp(-.5*D2*maha)*good
 return float(weights.sum()),int(good.sum()),int(np.any(good,axis=1).sum())
def run():
 cap={int(x['physical_frame_id']):x for x in read(E/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')};gt={int(x['frame']):x for x in read(E/'analysis/gt_pairs.csv')};upd={int(x['frame']):x for x in json.loads((E/'analysis/e1r_lidar_updates.json').read_text())}
 rows=[]
 for frame in (470,475,838,843,929,934,1431,1911):
  c=cap[frame];g=gt[frame];f=field(N/'gaussians'/f'E1_{frame}.bin');u=source(c['source_file']);pg,qg=pose(g,'gt');pm,qm=pose(c,'match');ps,qs=pose(c,'seed');prior=pm.copy();prior[:2]-=upd[frame]['raw_innovation_xy_m'];qp=qm
  tangent=qg.apply([1,0,0]);tangent[2]=0;tangent/=np.linalg.norm(tangent);lat=np.array([-tangent[1],tangent[0],0]);direction={'lat':lat,'long':tangent,'yaw':np.array([0.,0.,1.])}
  poses={'GT':(pg,qg),'Prior_translation_proxy':(prior,qp),'Seed':(ps,qs),'Match':(pm,qm)};basic={k:{'score':value(f,u,*v)[0],'gt_xy_error_m':float(np.linalg.norm(v[0][:2]-pg[:2])),'pairs':value(f,u,*v)[1]} for k,v in poses.items()}
  profiles={}
  for name,unit in direction.items():
   hs=np.linspace(-.3,.3,25) if name!='yaw' else np.deg2rad(np.linspace(-.4,.4,25));ref=(pg,qg);base=qg.apply(u)+pg;fixed=f.neighbors(base,False)
   for kind,assoc in [('dynamic',None),('fixed_GT',fixed)]:
    s=[];pairs=[]
    for h in hs:
     if name=='yaw':t=ref[0];q=Rotation.from_rotvec(unit*h)*ref[1]
     else:t=ref[0]+unit*h;q=ref[1]
     v,n,_=value(f,u,t,q,assoc);s.append(v);pairs.append(n)
    im=int(np.argmax(s));profiles[name+'_'+kind]={'offset_at_max':float(hs[im]),'score_GT':float(s[12]),'score_max':float(s[im]),'score_Match':basic['Match']['score'],'pairs_min_max':[min(pairs),max(pairs)],'profile':s}
  groups={}
  for name,mask in [('left',u[:,1]>=0),('right',u[:,1]<0),('near',u[:,0]<20),('far',u[:,0]>=20),('low',u[:,2]<3),('high',u[:,2]>=3)]:
   if not mask.any():continue
   vg,gg,sg=f.score(qg.apply(u[mask])+pg,'pf0');vm,gm,sm=f.score(qm.apply(u[mask])+pm,'pf0')
   groups[name]={'points':int(mask.sum()),'GT_score':vg,'Match_score':vm,'GT_lateral_gradient':float(np.sum(gg,axis=0)@lat),'GT_pairs':sg['pairs']}
  rows.append({'frame':frame,'window':int(g['window']),'speed_mps':float(g['speed_mps']),'source_n':len(u),'gaussian_n':len(f.mean),'poses':basic,'profiles':profiles,'groups':groups,'match_lateral_m':float(np.dot(pm-pg,lat)),'match_long_m':float(np.dot(pm-pg,tangent))})
  print(frame,'GT/Match',round(basic['GT']['score'],2),round(basic['Match']['score'],2),'lat max m',profiles['lat_dynamic']['offset_at_max'],flush=True)
 OUT.mkdir(parents=True,exist_ok=True);(OUT/'objective_profiles.json').write_text(json.dumps({'method':'native-equivalent PF0 DIRECT7; 8 inherited exact Gaussian dumps; GT only offline probe; fixed associations frozen at GT; prior translation reconstructed from innovation but orientation unavailable, so prior score is translation-only proxy','rows':rows},indent=2))
if __name__=='__main__':run()
