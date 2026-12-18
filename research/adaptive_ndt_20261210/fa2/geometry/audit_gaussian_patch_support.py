#!/usr/bin/env python3
"""Replay FA1 Patch construction and quantify its support/query approximations."""
import argparse, csv, hashlib, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField

E1CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
T8CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
PATCH_RESULT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results/e1_gaussian_patch_sentinel.json')
PHASE_RESULT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results/t8_grid_phase_sentinel_results.json')
E1_EVENTS=(16,26,46,65);T8_EVENTS=(1,45,89)
EDGES=np.array([0,.25,.5,1,2,4,np.inf])

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def pose(r,pre):
 p=np.array([float(r[pre+k]) for k in 'xyz']);q=np.array([float(r[pre+'q'+k]) for k in 'xyzw']);return p,Rotation.from_quat(q).as_matrix()
def disk_query(x,means,normals,radius,chunk=64):
 n=len(x);d=np.empty(n);ids=np.empty(n,dtype=np.int32);g=np.empty((n,3))
 for s in range(0,n,chunk):
  a=x[s:s+chunk];delta=a[:,None,:]-means[None,:,:];dn=np.einsum('nmi,mi->nm',delta,normals);tang=delta-dn[:,:,None]*normals[None,:,:];tn=np.linalg.norm(tang,axis=2);ex=np.maximum(tn-radius,0);e2=dn*dn+ex*ex;j=np.argmin(e2,axis=1);ii=np.arange(len(a));dj=delta[ii,j];nj=normals[j];tj=tang[ii,j];tnj=tn[ii,j];exj=ex[ii,j];dnj=dn[ii,j];scale=np.divide(exj,tnj,out=np.zeros_like(exj),where=tnj>1e-15);ids[s:s+len(a)]=j;d[s:s+len(a)]=np.sqrt(e2[ii,j]);g[s:s+len(a)]=dnj[:,None]*nj+scale[:,None]*tj
 return d,ids,g
def construction_counts(points,voxel=1.5,min_points=4,max_planarity=.15,min_linearity=.05,knn=16,cosine=.8):
 p=np.asarray(points,float);p=p[np.isfinite(p).all(axis=1)];bins=np.floor(p/voxel).astype(np.int64);tree=cKDTree(p);kk=min(max(6,int(knn)),len(p));_,near=tree.query(p,k=kk);nb=p[near];mu=nb.mean(axis=1);cen=nb-mu[:,None,:];cov=np.einsum('nki,nkj->nij',cen,cen)/kk;ev,U=np.linalg.eigh(cov);stable=(ev[:,1]>1e-12)&(ev[:,2]>1e-12)&(ev[:,0]/np.maximum(ev[:,1],1e-12)<max_planarity);pn=U[:,:,0]
 groups={}
 for i,b in enumerate(bins):groups.setdefault(tuple(b),[]).append(i)
 stage={'roi_points':len(p),'voxel_count':len(groups),'locally_stable_normal_points':int(stable.sum()),'no_stable_normal_points':int((~stable).sum()),'normal_clusters':0,'clusters_below_min_points':0,'clusters_nonplanar_or_degenerate':0,'clusters_below_linearity':0,'accepted_patch_components':0,'voxels_without_accepted_patch':0,'voxel_component_histogram':{}}
 accepted_total=0
 for ids in groups.values():
  valid=[i for i in ids if stable[i]];clusters=[]
  for i in valid:
   n=pn[i];best=-1;bestdot=cosine
   for ci,c in enumerate(clusters):
    d=abs(float(n@c['axis']))
    if d>bestdot:bestdot=d;best=ci
   if best<0:clusters.append({'axis':n.copy(),'ids':[i]})
   else:
    c=clusters[best];a=n if n@c['axis']>=0 else -n;c['ids'].append(i);c['axis']+=a;c['axis']/=np.linalg.norm(c['axis'])
  stage['normal_clusters']+=len(clusters);stage['voxel_component_histogram'][str(len(clusters))]=stage['voxel_component_histogram'].get(str(len(clusters)),0)+1;accepted=0
  for c in clusters:
   if len(c['ids'])<min_points:stage['clusters_below_min_points']+=1;continue
   a=p[c['ids']];m=a.mean(axis=0);C=(a-m).T@(a-m)/len(a);ev2,_=np.linalg.eigh(C)
   if ev2[1]<=1e-12 or ev2[2]<=1e-12 or ev2[0]<-1e-10 or ev2[0]/ev2[1]>max_planarity:stage['clusters_nonplanar_or_degenerate']+=1;continue
   if ev2[1]/ev2[2]<min_linearity:stage['clusters_below_linearity']+=1;continue
   accepted+=1;accepted_total+=1
  if accepted==0:stage['voxels_without_accepted_patch']+=1
 stage['accepted_patch_components']=accepted_total
 return stage

def summarize_query(field,pts,source,R,p,label):
 x=source@R.T+p;approxD,approxG,_=field.query_energy_gradient(x);exactD,exactIds,exactG=disk_query(x,field.patches.means,field.patches.normals,field.patches.radius);_,approxIds=field.tree.query(x,k=field.k)
 if field.k==1:approxIds=approxIds[:,None]
 delta=x[:,None,:]-field.patches.means[approxIds];n=field.patches.normals[approxIds];dn=np.einsum('nki,nki->nk',delta,n);tan=delta-dn[:,:,None]*n;tn=np.linalg.norm(tan,axis=2);ex=np.maximum(tn-field.patches.radius,0);e2=dn*dn+ex*ex;j=np.argmin(e2,axis=1);ii=np.arange(len(x));aids=approxIds[ii,j];ad=np.sqrt(e2[ii,j]);ag=dn[ii,j,None]*n[ii,j]+np.divide(ex[ii,j],tn[ii,j],out=np.zeros(len(x)),where=tn[ii,j]>1e-15)[:,None]*tan[ii,j]
 dd=ad-exactD;na=np.linalg.norm(ag,axis=1);ne=np.linalg.norm(exactG,axis=1);cos=np.divide(np.sum(ag*exactG,axis=1),na*ne,out=np.ones(len(x)),where=(na*ne)>1e-16);ang=np.degrees(np.arccos(np.clip(cos,-1,1)));neq=aids!=exactIds;bins=[]
 rotated=source@R.T
 robust={'quadratic':np.ones_like(exactD),'huber_1m':np.minimum(1.,1./np.maximum(exactD,1e-12)),'welsch_1m':np.exp(-.5*exactD**2)}
 pose_grads={}
 for name,w in robust.items():
  ge=exactG*w[:,None];pose_grads[name]=np.column_stack([ge,np.cross(rotated,ge)])
 for lo,hi in zip(EDGES[:-1],EDGES[1:]):
  m=(exactD>=lo)&(exactD<hi)
  bins.append({'distance_bin_m':[float(lo),float(hi) if np.isfinite(hi) else 'inf'],'n':int(m.sum()),'fraction':float(m.mean()),'gradient_translation_sum':np.sum(exactG[m],axis=0).tolist(),'gradient_translation_sum_norm':float(np.linalg.norm(np.sum(exactG[m],axis=0))),'mean_point_gradient_norm':float(np.mean(ne[m])) if m.any() else None,'rms_point_gradient_norm':float(np.sqrt(np.mean(ne[m]**2))) if m.any() else None,'loss_pose_gradient_contributions':{name:{'net_6d':np.sum(pg[m],axis=0).tolist(),'net_6d_norm':float(np.linalg.norm(np.sum(pg[m],axis=0))),'sum_point_gradient_norms':float(np.linalg.norm(pg[m],axis=1).sum())} for name,pg in pose_grads.items()}})
 # Exact and k=32 objective translation gradients (half squared-distance, summed over source).
 trans_exact=np.sum(exactG,axis=0);trans_approx=np.sum(ag,axis=0)
 return {'label':label,'source_points':len(x),'distance_quantiles_exact_m':np.percentile(exactD,[0,25,50,75,90,95,99,100]).tolist(),'support_fraction_lt_1m':float(np.mean(exactD<1)),'support_fraction_lt_0p5m':float(np.mean(exactD<.5)),'mean_exact_distance_m':float(exactD.mean()),'loss_total_cost':{'quadratic_mean_half_D2':float(np.mean(.5*exactD**2)),'huber_1m_mean':float(np.mean(np.where(exactD<=1,.5*exactD**2,exactD-.5))),'welsch_1m_mean':float(np.mean(1-np.exp(-.5*exactD**2)))},'loss_total_pose_gradient':{name:{'net_6d':np.sum(pg,axis=0).tolist(),'net_6d_norm':float(np.linalg.norm(np.sum(pg,axis=0))),'sum_point_gradient_norms':float(np.linalg.norm(pg,axis=1).sum())} for name,pg in pose_grads.items()},'distance_bin_contributions':bins,'nearest_patch_identity_mismatch_fraction':float(neq.mean()),'exact_vs_nearest32_distance_error_m_p50_p95_p99_max':np.percentile(np.abs(dd),[50,95,99,100]).tolist(),'nearest32_overestimate_gt_1cm_count':int((dd>.01).sum()),'nearest32_gradient_angle_deg_p50_p95_p99_max':np.percentile(ang,[50,95,99,100]).tolist(),'translation_gradient_exact_sum':trans_exact.tolist(),'translation_gradient_32_sum':trans_approx.tolist(),'translation_gradient_difference_norm':float(np.linalg.norm(trans_approx-trans_exact)),'exact_nearest_patch_ids_sample':exactIds[:64].tolist(),'nearest32_patch_ids_sample':aids[:64].tolist()}

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output',required=True);a=ap.parse_args();patch=json.load(open(PATCH_RESULT));t8=json.load(open(PHASE_RESULT));e1rows={int(r['event_id']):r for r in rows(E1CAP)};t8rows={int(r['event_id']):r for r in rows(T8CAP)};pr={int(r['event_id']):r for r in patch['results']};tr={int(r['event_id']):r for r in t8['results']};out=[]
 for dataset,events,index in [('E1',E1_EVENTS,e1rows),('T8',T8_EVENTS,t8rows)]:
  for eid in events:
   r=index[eid];source=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8);st=construction_counts(target)
   expected=pr[eid]['field']['patch_count'] if dataset=='E1' else None
   if expected is not None and expected!=field.patches.cells:raise RuntimeError(f'field identity mismatch E1 {eid}: {expected} vs {field.patches.cells}')
   poses=[]
   sp,sR=pose(r,'seed_');mp,mR=pose(r,'match_');poses.extend([('seed',sp,sR),('ndt_match',mp,mR)])
   if dataset=='E1':
    for method in ('quadratic','huber1m'):
     sol=pr[eid]['alignments'][method]['solution'];poses.append((method+'_terminal',np.asarray(sol['pose_xyz']),Rotation.from_quat(sol['pose_qxyzw']).as_matrix()))
   else:
    for ph in tr[eid]['phases']:
     al=ph['align'];poses.append(('udf_'+ph['phase'],np.asarray(al['pose_xyz']),Rotation.from_quat(al['pose_qxyzw']).as_matrix()))
   pq=[]
   for label,p,R in poses:pq.append(summarize_query(field,target,source,R,p,label))
   # Quantify footprint/support. Patch centers are a lossy geometry projection; compare their AABB to target ROI.
   low=target.min(axis=0);high=target.max(axis=0);plow=field.patches.means.min(axis=0);phigh=field.patches.means.max(axis=0)
   out.append({'dataset':dataset,'event_id':eid,'frame':int(r['physical_frame_id']),'header_ns':r['header_ns'],'source_sha256':sha(r['source_file']),'map_sha256':sha(r['map_file']),'source_n':len(source),'roi_points_n':len(target),'construction':st,'patch_field':{'patch_count':field.patches.cells,'actual_FA1_patch_count':expected,'rejected_voxel_count_current_snapshot':field.patches.rejected,'radius_m':field.patches.radius,'roi_bbox_xyz_m':[low.tolist(),high.tolist()],'patch_center_bbox_xyz_m':[plow.tolist(),phigh.tolist()],'center_bbox_span_ratio_xyz':((phigh-plow)/(high-low+1e-12)).tolist()},'queries':pq})
   print(dataset,eid,'source',len(source),'ROI',len(target),'patches',field.patches.cells,'unstable normals',st['no_stable_normal_points'],flush=True)
 report={'classification':'VALID_POSITIVE','scope':'FA1 Patch implementation support loss and k=32 center-neighbor approximation; exact all-disk query is offline reference','parameters':{'voxel_m':1.5,'min_points':4,'max_planarity_ratio':.15,'min_linearity_ratio':.05,'normal_knn':16,'normal_cosine':.8,'neighbor_centers':32,'radius_m':1.5},'source_hashes':{'script':sha(__file__),'fa1_patch_field':sha(ROOT/'research/adaptive_ndt_20261210/fa1/geometry/gaussian_patch_field.py'),'e1_patch_results':sha(PATCH_RESULT),'t8_phase_results':sha(PHASE_RESULT),'e1_capture_index':sha(E1CAP),'t8_capture_index':sha(T8CAP)},'events':out}
 Path(a.output).write_text(json.dumps(report,indent=2)+'\n');print('wrote',a.output)
if __name__=='__main__':main()
