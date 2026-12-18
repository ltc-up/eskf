#!/usr/bin/env python3
"""Analyze native NDT curvature/support and run predeclared spatial block controls."""
import argparse,csv,hashlib,json,subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

E1CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')
T8CAP=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
E1GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
T8GT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
BLOCK=5.0
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def pose_error(p,q,gp,gq):
 d=(np.asarray(p)-gp);R=Rotation.from_quat(q);G=Rotation.from_quat(gq);forward=G.apply([1,0,0]);forward=forward[:2]/np.linalg.norm(forward[:2]);lat=np.array([-forward[1],forward[0]]);yaw=(G.inv()*R).as_euler('xyz',degrees=True)[2];return {'xy_m':float(np.linalg.norm(d[:2])),'lateral_m':float(d[:2]@lat),'longitudinal_m':float(d[:2]@forward),'yaw_deg':float(yaw)}
def gt_for(dataset,hdr,frame,e1gt,t8gt):
 if dataset=='E1':
  g=e1gt[frame];return np.array([float(g['gt_'+k]) for k in 'xyz']),np.array([float(g['gt_q'+k]) for k in 'xyzw']),{'source':'E1 exact Header GT pair'}
 t=np.asarray([int(r['header_ns']) for r in t8gt],dtype=np.int64);P=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in t8gt]);Q=np.asarray([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in t8gt]);i=int(np.searchsorted(t,hdr));
 if i==0 or i==len(t) or t[i]-t[i-1]>30_000_000:raise ValueError(f'GT unsupported event {frame}')
 f=(hdr-t[i-1])/(t[i]-t[i-1]);p=P[i-1]+f*(P[i]-P[i-1]);s=Slerp(t.astype(float)*1e-9,Rotation.from_quat(Q));q=s([hdr*1e-9]).as_quat()[0];return p,q,{'source':'T8 full-pose same-Header interpolation','bracket_ms':(t[i]-t[i-1])/1e6}
def curvature(data):
 H=np.asarray(data['support']['hessian_native_coordinates_row_major'],float).reshape(6,6);H=(H+H.T)*.5;L=max(float(data['rms_lever_arm_m']),1e-9);D=np.diag([1.,1.,1.,L,L,L]);A=-np.linalg.inv(D)@H@np.linalg.inv(D);A=(A+A.T)*.5;ev,V=np.linalg.eigh(A);tol=max(np.max(np.abs(ev))*1e-9,1e-12);R=Rotation.from_quat(data['native_pose']['qxyzw']).as_matrix();lat=np.r_[-R[1,0],R[0,0],0.,0.,0.,0.];lat/=np.linalg.norm(lat[:3]);yaw=np.array([0,0,0,0,0,1.]);Q=np.column_stack([lat,yaw]);U,s,_=np.linalg.svd(Q.T,full_matrices=True);N=U[:,2:].T # rows are orthogonal nuisance basis in scaled parameter space
 # Correct null space: V from full SVD of Q.T is 6x6 right singular vectors.
 _,_,Vt=np.linalg.svd(Q.T,full_matrices=True);N=Vt[2:].T
 Ai=Q.T@A@Q;Ain=Q.T@A@N;Ann=N.T@A@N;ee=np.linalg.eigvalsh(Ann);pinv=np.linalg.pinv(Ann,rcond=1e-9);S=Ai-Ain@pinv@Ain.T;return {'coordinate_scaling':'u=[dx,dy,dz,L*droll,L*dpitch,L*dyaw], L=source RMS lever arm m; native Hessian is in [m,rad] Euler coordinates','negative_hessian_scaled_eigenvalues_per_m2':ev.tolist(),'positive_curvature_rank':int(np.sum(ev>tol)),'curvature_tolerance':float(tol),'weakest_direction_scaled':V[:,0].tolist(),'negative_direction_count':int(np.sum(ev < -tol)),'minimum_nuisance_eigenvalue_joint_lateral_yaw_per_m2':float(ee.min()),'joint_lateral_yaw_schur_per_m2':S.tolist(),'joint_lateral_yaw_schur_eigenvalues_per_m2':np.linalg.eigvalsh(S).tolist(),'lateral_fixed_other_dofs_curvature_per_m2':float(lat@A@lat),'yaw_fixed_other_dofs_curvature_per_m2':float(yaw@A@yaw),'is_covariance':False}
def block_summaries(data):
 t=np.asarray(data['native_pose']['xyz'],float);q=Rotation.from_quat(data['native_pose']['qxyzw']);R=q.as_matrix();by={}
 for p in data['point_support']:
  x=np.asarray(p['world'],float);src=np.asarray(p['source'],float);g=np.asarray(p['translation_gradient'],float);rot=R@src;g6=np.r_[g,np.cross(rot,g)];key=tuple(np.floor(x/BLOCK).astype(int));b=by.setdefault(key,{'n':0,'response':0.,'sum_point_grad_norm':0.,'gradient6':np.zeros(6),'point_indices':[],'bbox_min':x.copy(),'bbox_max':x.copy()});b['n']+=1;b['response']+=float(p['response_sum']);b['sum_point_grad_norm']+=float(np.linalg.norm(g6));b['gradient6']+=g6;b['point_indices'].append(int(p['i']));b['bbox_min']=np.minimum(b['bbox_min'],x);b['bbox_max']=np.maximum(b['bbox_max'],x)
 for k,b in by.items():b['gradient6']=b['gradient6'].tolist();b['bbox_min']=b['bbox_min'].tolist();b['bbox_max']=b['bbox_max'].tolist();b['key']=[int(v) for v in k];b['net_gradient6_norm']=float(np.linalg.norm(b['gradient6']))
 return list(by.values())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--binary',required=True);ap.add_argument('--filter-binary',required=True);ap.add_argument('--native-dir',required=True);ap.add_argument('--outdir',required=True);a=ap.parse_args();native_dir=Path(a.native_dir);outdir=Path(a.outdir);work=outdir/'block_runs';work.mkdir(parents=True,exist_ok=True);native=json.load(open(native_dir/'native_ndt_qualification.json'));e1caps={int(r['event_id']):r for r in rows(E1CAP)};t8caps={int(r['event_id']):r for r in rows(T8CAP)};e1gt={int(r['frame']):r for r in rows(E1GT)};t8gt=rows(T8GT);report=[];block_rows=[]
 for ref in native['results']:
  d=json.load(open(ref['path']));frame=ref['frame'];dataset=ref['dataset'];cap=(e1caps if dataset=='E1' else t8caps)[ref['event_id']];gtp,gtq,gtmeta=gt_for(dataset,int(cap['header_ns']),frame,e1gt,t8gt);err=pose_error(d['native_pose']['xyz'],d['native_pose']['qxyzw'],gtp,gtq);info=curvature(d);blocks=block_summaries(d);n=d['source_n'];min_n=max(10,int(np.ceil(.01*n)));eligible=[b for b in blocks if min_n<=b['n']<=.25*n];eligible.sort(key=lambda b:b['sum_point_grad_norm']);selected=[]
  if len(eligible)>=3:
   selected=[('weak',eligible[0]),('ordinary',eligible[len(eligible)//2]),('high',eligible[-1])]
  point_n=np.asarray([p['i'] for p in d['point_support']],int);rng=np.random.default_rng(20261212+frame)
  base_summary={'dataset':dataset,'event_id':ref['event_id'],'frame':frame,'gt':gtmeta,'native':{'fitness':d['fitness'],'score':d['score'],'coverage_fraction':d['support']['coverage_fraction'],'pairs':d['support']['pairs'],'response_mean_all_source':d['support']['mean_native_response_over_all_source'],'error':err},'curvature':info,'source_n':n,'world_block_count':len(blocks),'eligible_block_count':len(eligible),'min_block_points':min_n,'blocks':[{k:v for k,v in b.items() if k!='point_indices'} for b in blocks]}
  report.append(base_summary)
  for tier,b in selected:
   indices=np.asarray(b['point_indices'],int);rand=np.sort(rng.choice(point_n,size=len(indices),replace=False))
   for kind,deleted in [('world_block',indices),('random_count_control',rand)]:
    tag=f'{dataset}_{frame}_{tier}_{kind}';omit=work/f'{tag}.indices';omit.write_text('\n'.join(map(str,deleted.tolist()))+'\n');filtered=work/f'{tag}.pcd';subprocess.run([a.filter_binary,cap['source_file'],str(omit),str(filtered)],check=True,capture_output=True,text=True);resultpath=work/f'{tag}.json';seed=[cap['seed_'+k] for k in 'xyz']+[cap['seed_q'+k] for k in 'xyzw'];cmd=[a.binary,cap['map_file'],str(filtered),str(resultpath),*seed,str(frame),'summary'];runlog='reused_existing_result'
    if not resultpath.exists():
     cp=subprocess.run(cmd,check=True,capture_output=True,text=True);runlog=cp.stderr.strip()
    rr=json.loads(resultpath.read_text());re=pose_error(rr['native_pose']['xyz'],rr['native_pose']['qxyzw'],gtp,gtq);entry={'dataset':dataset,'event_id':ref['event_id'],'frame':frame,'tier':tier,'kind':kind,'block_key_5m':b['key'] if kind=='world_block' else None,'deleted_points':len(deleted),'deleted_fraction':len(deleted)/n,'block_gradient6':b['gradient6'] if kind=='world_block' else None,'block_sum_point_grad_norm':b['sum_point_grad_norm'] if kind=='world_block' else None,'native_converged':rr['converged'],'iterations':rr['iterations'],'fitness':rr['fitness'],'score':rr['score'],'coverage_fraction':rr['support']['coverage_fraction'],'pairs':rr['support']['pairs'],'pose_xyz':rr['native_pose']['xyz'],'pose_qxyzw':rr['native_pose']['qxyzw'],'error':re,'translation_change_from_native_m':float(np.linalg.norm(np.asarray(rr['native_pose']['xyz'])-np.asarray(d['native_pose']['xyz']))),'yaw_change_from_native_deg':float((Rotation.from_quat(rr['native_pose']['qxyzw'])*Rotation.from_quat(d['native_pose']['qxyzw']).inv()).as_euler('xyz',degrees=True)[2]),'filtered_source_sha256':sha(filtered),'run_stderr':runlog};block_rows.append(entry)
   print(dataset,frame,tier,'n',len(indices),'block/random dxy',round(block_rows[-2]['translation_change_from_native_m'],4),round(block_rows[-1]['translation_change_from_native_m'],4),flush=True)
 json.dump({'classification':'INSUFFICIENT_EVIDENCE','semantics':'native NDT local curvature and fixed-5m spatial deletion sensitivity; no value is calibrated as pose covariance','block_definition_m':BLOCK,'selection_rule_before_GT_review':{'minimum_block_points':'>= max(10, 1% of source)','maximum_block_fraction':'<=25%','tiers':'rank eligible blocks by sum of per-point native score-gradient norms in the 6D map-left tangent proxy; choose minimum, median-rank, maximum','random_control':'same point count, deterministic seed 20261212 + physical frame; map and first-consumed Seed fixed'},'native_frames':report,'source_hashes':{'script':sha(__file__),'native_summary':sha(native_dir/'native_ndt_qualification.json'),'e1_capture':sha(E1CAP),'t8_capture':sha(T8CAP)},'block_realignments':block_rows},open(outdir/'ndt_direction_information.json','w'),indent=2)
 with open(outdir/'block_realign_results.csv','w',newline='') as f:
  fields=sorted({k for r in block_rows for k,v in r.items() if not isinstance(v,(dict,list))});w=csv.DictWriter(f,fieldnames=fields);w.writeheader();
  for r in block_rows:w.writerow({k:v for k,v in r.items() if k in fields})
 print('wrote',outdir/'ndt_direction_information.json','and',outdir/'block_realign_results.csv')
if __name__=='__main__':main()
