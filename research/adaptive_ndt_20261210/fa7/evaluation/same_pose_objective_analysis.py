#!/usr/bin/env python3
"""FA7 mandatory same-pose objective/gradient/profile analysis for NDT, UDF and G1-B."""
import csv, hashlib, json, math, sys, time, os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize
from scipy.spatial import cKDTree

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components, NativeSurfaceScore
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField, RADIUS_M, CAP_M2, EPSILON, _compact, _cap, _smoothstep

BASE=Path('/media/ltc/新加卷/autoeagle')
ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
CAP=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv'
GT=BASE/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv'
SIMGT=BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
CHAIN=BASE/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/seed_prior_match_gt.json'
PRIOR=ARCH/'prior_reconstruction.json'
UDF=BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_normal_raw.json'
FA6=BASE/'eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/e1_diagnostic.json'
NATIVE_MAN=ARCH/'native_exports/manifest.json'
CACHE=BASE/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/udf_e1_cache'
WINDOW_FRAMES={1:set(range(470,480)),2:set(range(838,848)),4:set(range(1165,1175)),6:set(range(1906,1916))}
FRAMES=set().union(*WINDOW_FRAMES.values())
if os.environ.get('FA7_WINDOW_FILTER'):FRAMES=WINDOW_FRAMES[int(os.environ['FA7_WINDOW_FILTER'])]
SENTINELS={470,474,479,838,843,847,1165,1170,1174,1906,1911,1915}
PROFILE_FRAMES={474,843,1170,1911}
RES=1.5
OFF7=np.array([[0,0,0],[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]],int)

def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(p,q):return np.asarray(p,float),Rotation.from_quat(np.asarray(q,float))
def vec_pose_row(r,prefix):return pose([float(r[prefix+'_'+a]) for a in 'xyz'],[float(r[prefix+'_q'+a]) for a in 'xyzw'])
def skew(v):
 x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
def rotvec_from(R):return Rotation.from_matrix(R).as_rotvec()
def se3_right_delta(pose0,pose1):
 p0,R0=pose0;p1,R1=pose1;return np.r_[R0.inv().apply(p1-p0),rotvec_from(R0.as_matrix().T@R1.as_matrix())]
def body_to_map_gradient(g,R):return np.r_[R.apply(g[:3]),R.apply(g[3:])]
def right_jac(source,R):
  out=np.empty((len(source),3,6));out[:,:,:3]=R.as_matrix()[None,:,:]
  out[:,:,3:]=-np.einsum('ij,njk->nik',R.as_matrix(),np.asarray([skew(v) for v in source]))
  return out
def apply_right(pose0,xi):
 p,R=pose0;return p+R.apply(xi[:3]),R*Rotation.from_rotvec(xi[3:])

class NDTField:
 def __init__(self,export,source):
  self.export=export;self.source=np.asarray(source,float);self.d1=float(export['gauss_d1']);self.d2=float(export['gauss_d2'])
  c=export['gaussian_cells'];self.keys=np.asarray([x['key'] for x in c],np.int32);self.means=np.asarray([x['mean'] for x in c],float)
  self.icov=np.asarray([x['inverse_covariance_row_major'] for x in c],float).reshape(-1,3,3);self.key_to_i={tuple(k):i for i,k in enumerate(self.keys)}
  if len(self.key_to_i)!=len(self.keys):raise ValueError('duplicate Gaussian key')
  # Validate actual PCL voxel keys and per-point responses exported from native DIRECT7.
  # Older FA2 export inferred a cell key as floor(mean/resolution), which is not valid
  # when the sample mean lies across a voxel boundary; this FA7 runner checks the key
  # returned by the native neighborhood directly.
  mismatches=0;response_errors=[];native_pairs=0
  for row in export['point_support']:
   x=np.asarray(row['world'],float);got={tuple(a['key']) for a in row['associations']};ids=self.associations(x[None,:])[0];pred={tuple(self.keys[j]) for j in ids if j>=0};mismatches+=got!=pred;response=0.
   for j in ids:
    if j<0:continue
    d=x-self.means[j];response+=-self.d1*np.exp(-.5*self.d2*(d@self.icov[j]@d))
   response_errors.append(abs(response-float(row['response_sum'])));native_pairs+=len(row['associations'])
  self.identity_audit={'point_count':len(export['point_support']),'direct7_identity_mismatch_points':int(mismatches),'direct7_pair_count_python':int(sum(len(self.associations(np.asarray([p['world']]))[0][self.associations(np.asarray([p['world']]))[0]>=0]) for p in export['point_support'])),'direct7_pair_count_native':int(native_pairs),'max_native_response_reproduction_error':float(max(response_errors,default=0.)),'p99_native_response_reproduction_error':float(np.percentile(response_errors,99)) if response_errors else 0.}
  if mismatches:raise ValueError(f'DIRECT7 actual voxel key mismatch: {mismatches} points')
  if self.identity_audit['max_native_response_reproduction_error']>1e-7:raise ValueError('native Gaussian response failed reproduction')
 def associations(self,x):
  base=np.floor(np.asarray(x)/RES).astype(np.int32);ids=np.full((len(x),7),-1,np.int32)
  for k,off in enumerate(OFF7):ids[:,k]=[self.key_to_i.get(tuple(b+off),-1) for b in base]
  return ids
 def evaluate(self,pose0,source,freeze_ids=None):
  p,R=pose0;src=np.asarray(source,float);x=src@R.as_matrix().T+p
  ids=self.associations(x) if freeze_ids is None else freeze_ids
  pi,pj=np.where(ids>=0);ci=ids[pi,pj];d=x[pi]-self.means[ci]
  b=np.einsum('nij,nj->ni',self.icov[ci],d);q=np.einsum('ni,ni->n',d,b)
  s=-self.d1*np.exp(-.5*self.d2*q);gx=-self.d2*s[:,None]*b
  gm=np.zeros_like(src);np.add.at(gm,pi,gx)
  # NDT is maximized by the native implementation. Minimize -score, normalized per source.
  gm=-gm/len(src);J=right_jac(src,R);g=np.einsum('ni,nij->j',gm,J)
  return {'value':float(-s.sum()/len(src)),'gradient':g,'score':float(s.sum()),'support':int(np.count_nonzero(np.any(ids>=0,axis=1))),
          'pair_count':int(len(pi)),'assoc_ids':ids,'point_grad_map':gm}

class UDFField:
 def __init__(self,meta):
  self.meta=meta;self.grid=np.load(meta['grid_file'],mmap_mode='r');self.lo=np.asarray(meta['lo'],float);self.shape=np.asarray(meta['shape'],int);self.h=float(meta['spacing']);self.dmax=float(meta['dmax'])
  if list(self.grid.shape)!=list(self.shape):raise ValueError('UDF grid shape mismatch')
  if sha(meta['grid_file'])!=meta['grid_sha256']:raise ValueError('UDF grid hash mismatch')
 def distance(self,x):
  u=(x-self.lo)/self.h;i=np.floor(u).astype(np.int64);f=u-i;valid=np.all((i>=0)&(i+1<self.shape),axis=1)
  d=np.full(len(x),self.dmax);gd=np.zeros_like(x);iv=i[valid];fv=f[valid];dv=np.zeros(len(iv));gv=np.zeros((len(iv),3))
  for a in (0,1):
   for b in (0,1):
    for c in (0,1):
     wx=fv[:,0] if a else 1-fv[:,0];wy=fv[:,1] if b else 1-fv[:,1];wz=fv[:,2] if c else 1-fv[:,2];v=self.grid[iv[:,0]+a,iv[:,1]+b,iv[:,2]+c]
     dv+=wx*wy*wz*v;gv[:,0]+=(1 if a else -1)*wy*wz*v/self.h;gv[:,1]+=(1 if b else -1)*wx*wz*v/self.h;gv[:,2]+=(1 if c else -1)*wx*wy*v/self.h
  d[valid]=dv;gd[valid]=gv;return d,gd,valid,i
 def evaluate(self,pose0,source,nearest_tree=None):
  p,R=pose0;src=np.asarray(source,float);x=src@R.as_matrix().T+p;d,gd,valid,cell=self.distance(x);psi=np.minimum(d,1.)
  gx=(psi[:,None]*gd)/len(src);g=np.einsum('ni,nij->j',gx,right_jac(src,R))
  near=None if nearest_tree is None else nearest_tree.query(x,k=1,workers=1)[1]
  return {'value':float(np.mean(np.where(d<=1.,.5*d*d,d-.5))),'gradient':g,'support':int(valid.sum()),'support_fraction':float(valid.mean()),'distance_lt1_fraction':float(np.mean(d<1.)),
          'grid_cells':cell,'nearest_ids':near,'point_grad_map':gx,'distances':d}

def g1_decompose(field,x):
 """Evaluate actual G1 winner and exact geometry/weight/support gradient pieces."""
 n=len(x);cost=np.empty(n);parts=np.zeros((n,4,3));winner=np.full(n,-1,int);support_count=np.zeros(n,int);component_count=np.zeros(n,int)
 neigh=field.tree.query_ball_point(x,RADIUS_M,workers=1) if field.tree is not None else [[] for _ in range(n)]
 for i,ci0 in enumerate(neigh):
  if not ci0:cost[i]=CAP_M2;continue
  ci=np.asarray(ci0,int);delta=x[i]-field.centers[ci];a,ga=_compact(delta,RADIUS_M)
  keep=a>0;ci=ci[keep];a=a[keep];ga=ga[keep];delta=delta[keep];axis=field.axes[ci];r=np.einsum('ij,ij->i',delta,axis);loss=r*r;gl=(2*r)[:,None]*axis;st=field.structure[ci]
  cand=[]
  for ss in np.unique(st):
   ix=np.where(st==ss)[0];S=float(a[ix].sum());T=float(np.dot(a[ix],loss[ix]));F=T/S;dS=ga[ix].sum(0);ggeom=(a[ix,None]*gl[ix]).sum(0);gweight=(ga[ix]*(loss[ix]-F)[:,None]).sum(0);h,dh=_smoothstep(np.array([S]));h=float(h[0]);dh=float(dh[0]);ell=float(_cap(np.array([F]))[0]);dl=CAP_M2**2/(CAP_M2+F)**2
   c=h*ell+(1-h)*CAP_M2;gp0=h*dl*ggeom/S;gp1=h*dl*gweight/S;gp2=(ell-CAP_M2)*dh*dS
   cand.append((c,int(ss),gp0,gp1,gp2,S,len(ix)))
  best=min(cand,key=lambda z:(z[0],z[1]));cost[i]=best[0];winner[i]=best[1];parts[i,0]=best[2];parts[i,1]=best[3];parts[i,2]=best[4];support_count[i]=best[5];component_count[i]=best[6]
 return cost,parts,winner,support_count,component_count

def g1_eval(field,pose0,source):
 p,R=pose0;src=np.asarray(source,float);x=src@R.as_matrix().T+p
 qr=field.query(x,arm='G1');cost,parts,winner,support_count,component_count=g1_decompose(field,x)
 if np.max(np.abs(cost-qr.cost))>2e-8:raise ValueError(f'G1 decomposition cost differs: {np.max(np.abs(cost-qr.cost))}')
 gparts=np.einsum('nki,nij->kj',parts,right_jac(src,R))/len(src)
 g=np.einsum('ni,nij->j',qr.gradient/len(src),right_jac(src,R))
 if np.max(np.abs(gparts.sum(0)-g))>2e-6:raise ValueError(f'G1 gradient decomposition mismatch: {np.max(np.abs(gparts.sum(0)-g))}')
 return {'value':float(np.mean(qr.cost)),'gradient':g,'parts':gparts,'support':int(np.count_nonzero(qr.supported)),'support_fraction':float(np.mean(qr.supported)),
         'plane_fraction':float(np.mean(qr.plane_used)),'winner_ids':winner,'support_components':support_count,'selected_component_count':component_count,
         'point_grad_map':qr.gradient/len(src)}

def finite_hessian(eval_fn,pose0,source_scale,eps=1e-4):
 H=np.zeros((6,6));g0=eval_fn(pose0)['gradient'];
 for k in range(6):
  h=eps if k<3 else eps/source_scale;v=np.zeros(6);v[k]=h
  gp=eval_fn(apply_right(pose0,v))['gradient'];gm=eval_fn(apply_right(pose0,-v))['gradient']
  H[:,k]=(gp-gm)/(2*eps)
 # Coordinates are z=[translation metres, lever-arm metres * rotation radians].
 S=np.diag([1.,1.,1.,1/source_scale,1/source_scale,1/source_scale])
 Hz=S@H@S
 return .5*(Hz+Hz.T)

def metric_errors(p,R,gp,gR):
 d=p-gp;f=gR.apply([1.,0.,0.]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0]);e=(gR.inv()*R).as_euler('xyz',degrees=True)
 return {'lat_m':float(d@lat),'long_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),'z_m':float(d[2]),'roll_deg':float(e[0]),'pitch_deg':float(e[1]),'yaw_deg':float(e[2])}
def profile_values(eval_fn,pose0,lat_axis,long_axis,lat_vals,yaw_vals):
 lat_vals=np.linspace(lat_vals[0],lat_vals[-1],7);yaw_vals=np.linspace(yaw_vals[0],yaw_vals[-1],5)
 values=np.empty((len(lat_vals),len(yaw_vals)))
 for i,la in enumerate(lat_vals):
  for j,yaw in enumerate(yaw_vals):
   q=Rotation.from_rotvec([0,0,yaw]);pr=(pose0[0]+lat_axis*la,q*pose0[1]);values[i,j]=eval_fn(pr)['value']
 return values
def profile_with_nuisance(eval_fn,pose0,lat_axis,long_axis,lat_vals,yaw_vals):
 coarse_lat=np.linspace(lat_vals[0],lat_vals[-1],5);coarse_yaw=np.linspace(yaw_vals[0],yaw_vals[-1],5)
 values=np.empty((len(coarse_lat),len(coarse_yaw)));items=[]
 for i,la in enumerate(coarse_lat):
  for j,yaw in enumerate(coarse_yaw):
   base=(pose0[0]+lat_axis*la,Rotation.from_rotvec([0,0,yaw])*pose0[1]);cur=base;f=eval_fn(cur)['value'];steps=0
   for it in range(2):
    z=eval_fn(cur);gm=body_to_map_gradient(z['gradient'],cur[1]);d=-np.array([gm[:3]@long_axis,gm[2],gm[3],gm[4]])
    if np.linalg.norm(d)<1e-7:break
    alpha=min(.02/max(np.linalg.norm(d[:2]),1e-9),.2);accepted=False
    for _ in range(4):
     pp=cur[0]+alpha*d[0]*long_axis+alpha*d[1]*np.array([0,0,1]);rr=Rotation.from_rotvec(alpha*np.array([d[2],d[3],0]))*cur[1];trial=(pp,rr);ft=eval_fn(trial)['value']
     if ft<f-1e-12:cur=trial;f=ft;accepted=True;steps+=1;break
     alpha*=.5
    if not accepted:break
   values[i,j]=f;items.append({'lat_m':float(la),'yaw_rad':float(yaw),'optimized_value':float(f),'nuisance_steps':steps})
 return values,items

def main():
 cap=rows(CAP);cap_by={int(r['physical_frame_id']):r for r in cap};gt_by={int(r['header_ns']):r for r in rows(GT)}
 prior=json.load(open(PRIOR));prior_by={int(x['header_ns']):x for x in prior['rows']};chain=json.load(open(CHAIN));chain_by={int(x['header_ns']):x for x in chain['rows']}
 udfj=json.load(open(UDF));udf_by={int(x['frame']):x for x in udfj['results']};udfmeta={x['map_sha256']:x for x in udfj['fields']}
 fa=json.load(open(FA6));fa_by={int(x['frame']):x for x in fa['events']};native_m=json.load(open(NATIVE_MAN));native_by={x['map_sha256']:json.load(open(x['export_path'])) for x in native_m['maps']}
 frame_rows=[];profile_records=[];diag_records=[];switch_summary=[];identity=[]
 for fr in sorted(FRAMES):
  c=cap_by[fr];h=int(c['header_ns']);gt=gt_by[h];gpos=np.array([float(gt['gt_'+k]) for k in 'xyz']);gR=Rotation.from_quat([float(gt['gt_q'+k]) for k in 'xyzw']);source=pcd.read_pcd_xyz(c['source_file']);target=pcd.read_pcd_xyz(c['map_file']);msha=sha(c['map_file']);ssha=sha(c['source_file'])
  if fr not in udf_by or udf_by[fr]['source_sha256']!=ssha or udf_by[fr]['map_sha256']!=msha:raise ValueError(f'input identity mismatch at {fr}')
  um=udfmeta.get(msha)
  if um is None:raise ValueError(f'no UDF grid for ROI SHA {msha}')
  nd=native_by[msha];nfield=NDTField(nd,source);components,stats=build_components(target);gfield=ContinuousGeometryField(components,grouping='consistent')
  uf=UDFField(um);nearest_tree=cKDTree(target)
  seed=vec_pose_row(c,'seed');pr=pose(prior_by[h]['prior_xyz'],prior_by[h]['prior_qxyzw']);nm=pose(prior_by[h]['match_mcap_xyz'],prior_by[h]['match_mcap_qxyzw'])
  urow=udf_by[fr];up=pose(urow['pose_xyz'],urow['pose_qxyzw']);gfit=fa_by[fr]['fits']['G1B'];gp=pose(gfit['pose_xyz'],gfit['pose_qxyzw']);gtp=(gpos,gR)
  poses={'consumed_seed':seed,'scan_time_prior':pr,'ndt_match':nm,'udf_endpoint':up,'g1b_endpoint':gp,'gt':gtp}
  evals={'NDT':lambda pp:nfield.evaluate(pp,source),'UDF':lambda pp:uf.evaluate(pp,source,nearest_tree),'G1B':lambda pp:g1_eval(gfield,pp,source)}
  radius=float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1))));radius=max(radius,1e-6)
  out={'frame':fr,'event_id':int(c['event_id']),'header_ns':h,'window':int(gt['window']),'source_sha256':ssha,'map_sha256':msha,'seed_header_ns':int(c['seed_header_ns']),'source_points':len(source),'target_points':len(target),
       'native_gaussian_count':len(nd['gaussian_cells']),'native_identity_audit':nfield.identity_audit,'g1_component_stats':stats,'udf_grid_key':um['key'],'udf_grid_sha256':um['grid_sha256'],'source_rms_lever_arm_m':radius,'poses':{},'evaluations':{}}
  for pname,pp in poses.items():
   pe={'xyz':pp[0].tolist(),'qxyzw':pp[1].as_quat().tolist(),'gt_error':metric_errors(pp[0],pp[1],gpos,gR)};out['poses'][pname]=pe
   for method,fn0 in evals.items():
    fn=lambda px,fn0=fn0:fn0(px);z=fn(pp);err=metric_errors(pp[0],pp[1],gpos,gR);xi=se3_right_delta(pp,gtp);corr=np.r_[xi[:3],radius*xi[3:]];g=z['gradient'];gs=np.r_[g[:3],g[3:]/radius];direction=-gs;cos=float(direction@corr/(np.linalg.norm(direction)*np.linalg.norm(corr))) if np.linalg.norm(direction)*np.linalg.norm(corr)>1e-20 else None
    # actual finite perturbations along 1 cm toward GT and along normalized descent direction
    dgt=xi.copy();dgt*=min(.01/max(np.linalg.norm(np.r_[dgt[:3],radius*dgt[3:]]),1e-12),1.)
    dgrad=np.r_[-gs[:3],-gs[3:]/radius];norm=max(np.linalg.norm(np.r_[dgrad[:3],radius*dgrad[3:]]),1e-12);dgrad*=.01/norm
    gt_change=fn(apply_right(pp,dgt))['value']-z['value'];grad_change=fn(apply_right(pp,dgrad))['value']-z['value']
    result={'value':z['value'],'gradient_right_body':g.tolist(),'scaled_gradient_dual':[float(x) for x in gs],
      'gradient_norm_scaled':float(np.linalg.norm(gs)),'gradient_descent_vs_gt_correction_cosine':cos,'gt_correction_right_body':xi.tolist(),
      'actual_1cm_gt_direction_cost_delta':float(gt_change),'actual_1cm_gradient_descent_cost_delta':float(grad_change),
      'support':z.get('support'),'support_fraction':z.get('support_fraction'),'extra':{k:v for k,v in z.items() if k not in ('gradient','point_grad_map','assoc_ids','nearest_ids','grid_cells','distances','parts','winner_ids','support_components','selected_component_count')}}
    if method=='G1B':
     result['gradient_decomposition_right_body']={k:z['parts'][i].tolist() for i,k in enumerate(['geometry_residual','normalized_weight_derivative','finite_support_transition'])}
     result['gradient_decomposition_sum_error']=float(np.linalg.norm(z['parts'].sum(0)-g))
     result['winning_structure_count']=int(len(np.unique(z['winner_ids'][z['winner_ids']>=0])))
     result['single_component_source_fraction']=float(np.mean(z['selected_component_count']==1))
     result['multi_component_source_fraction']=float(np.mean(z['selected_component_count']>1))
    if method=='UDF':
     xyz=source@pp[1].as_matrix().T+pp[0];dist,ids=nearest_tree.query(xyz,k=1,workers=1);result['nearest_point_support_fraction_lt_4m']=float(np.mean(dist<4.));result['grid_valid_fraction']=float(z['support_fraction'])
    if method=='NDT':
     result['dynamic_direct7_pairs']=z['pair_count'];result['native_cell_support_fraction']=float(z['support']/len(source))
    out['evaluations'].setdefault(pname,{})[method]=result
  # Full finite-difference 6x6 curvature at native match sentinels; compare all three
  # objectives at the GT for one middle frame per physical window. Full gradients remain
  # recorded at all six poses in all 40 frames.
  if fr in SENTINELS:
   curvature_poses={'ndt_match':poses['ndt_match']}
   if fr in PROFILE_FRAMES:curvature_poses['gt']=poses['gt']
   for pname,pp in curvature_poses.items():
    for method,fn in evals.items():
     if method=='NDT':
      central=fn(pp);baseids=central['assoc_ids']
      fixed=lambda px: nfield.evaluate(px,source,freeze_ids=baseids)
      H=finite_hessian(fixed,pp,radius);dynamicH=finite_hessian(fn,pp,radius)
      perturb_ids=[]
      for k in range(6):
       eps=1e-4 if k<3 else 1e-4/radius;v=np.zeros(6);v[k]=eps
       perturb_ids.append((nfield.evaluate(apply_right(pp,v),source)['assoc_ids'],nfield.evaluate(apply_right(pp,-v),source)['assoc_ids']))
      switch_count=sum(int(np.count_nonzero(a!=baseids)+np.count_nonzero(b!=baseids)) for a,b in perturb_ids)
      info={'fixed_association_hessian_scaled':H.tolist(),'dynamic_association_hessian_scaled':dynamicH.tolist(),'association_identity_changes_over_12_axis_probes':switch_count,
       'fixed_eigenvalues':np.linalg.eigvalsh(H).tolist(),'dynamic_eigenvalues':np.linalg.eigvalsh(dynamicH).tolist(),'curvature_semantics':'finite-difference local objective curvature in z=[body translation m, source RMS lever arm times body rotation]'}
     else:
      H=finite_hessian(fn,pp,radius);info={'hessian_scaled':H.tolist(),'eigenvalues':np.linalg.eigvalsh(H).tolist(),'curvature_semantics':'finite-difference local objective curvature; nonsmooth support/structure transitions are diagnostic, not covariance'}
     out['evaluations'][pname][method]['local_curvature']=info
  frame_rows.append(out);print('FRAME',fr,'window',gt['window'],'support',out['evaluations']['ndt_match']['NDT']['support'],out['evaluations']['ndt_match']['UDF']['support_fraction'],out['evaluations']['ndt_match']['G1B']['support_fraction'],flush=True)
  # Profile fixed slices for preselected early/mid/late frames in all four archived windows.
  if fr in SENTINELS:
   heading=gR.apply([1.,0,0]);heading[2]=0;heading/=np.linalg.norm(heading);lat=np.array([-heading[1],heading[0],0]);lon=heading
   lat_vals=np.linspace(-.30,.30,13);yaw_vals=np.radians(np.linspace(-.4,.4,9))
   for method,fn in evals.items():
    vals=profile_values(fn,nm,lat,lon,lat_vals,yaw_vals)
    profile_records.append({'frame':fr,'window':int(gt['window']),'physical_scene':'bend_1' if fr in range(470,480) else ('straight' if fr in range(838,848) else 'bend_2'),'method':method,'reference':'NDT match','slice':'other pose dimensions fixed','lateral_grid_m':lat_vals.tolist(),'yaw_grid_deg':np.degrees(yaw_vals).tolist(),'objective_grid':vals.tolist(),'grid_min_lateral_m':float(lat_vals[np.unravel_index(np.argmin(vals),vals.shape)[0]]),'grid_min_yaw_deg':float(np.degrees(yaw_vals[np.unravel_index(np.argmin(vals),vals.shape)[1]])),'minimum_on_boundary':bool(np.argmin(vals)//len(yaw_vals) in (0,len(lat_vals)-1) or np.argmin(vals)%len(yaw_vals) in (0,len(yaw_vals)-1))})
   if fr in PROFILE_FRAMES and fr==843:
    for method,fn in evals.items():
     vals,trace=profile_with_nuisance(fn,nm,lat,lon,lat_vals,yaw_vals)
     profile_records.append({'frame':fr,'window':int(gt['window']),'physical_scene':'bend_1' if fr in range(470,480) else ('straight' if fr in range(838,848) else 'bend_2'),'method':method,'reference':'NDT match','slice':'nuisance longitudinal,z,roll,pitch locally optimized, lateral+yaw fixed','lateral_grid_m':lat_vals.tolist(),'yaw_grid_deg':np.degrees(yaw_vals).tolist(),'objective_grid':vals.tolist(),'minimum_on_boundary':bool(np.argmin(vals)//len(yaw_vals) in (0,len(lat_vals)-1) or np.argmin(vals)%len(yaw_vals) in (0,len(yaw_vals)-1)),'nuisance_trace':trace})
  del source,target,gfield,uf
  # Crash-safe per-frame checkpoints: a long window run can be resumed without losing
  # already completed fixed-input frames. Final aggregate files are emitted below too.
  ARCH.mkdir(parents=True,exist_ok=True);(ARCH/'objective_profiles').mkdir(exist_ok=True)
  (ARCH/f'p2_window_{gt["window"]}_checkpoint.json').write_text(json.dumps({'completed_frames':[x['frame'] for x in frame_rows],'frames':frame_rows,'profiles':profile_records},allow_nan=False))
 ARCH.mkdir(parents=True,exist_ok=True)
 (ARCH/'objective_profiles').mkdir(exist_ok=True)
 (ARCH/'gradient_decomposition').mkdir(exist_ok=True)
 (ARCH/'objective_profiles/same_pose_objectives.json').write_text(json.dumps({'frame_count':len(frame_rows),'pose_names':['consumed_seed','scan_time_prior','ndt_match','udf_endpoint','g1b_endpoint','gt'],'methods':['NDT','UDF','G1B'],'pose_coordinate_contract':'right-body SE(3), body translation metres, body rotation radians; angular coordinate scaled by source RMS lever arm for comparison','ndt_sign':'minimize negative native DIRECT7 score, equivalent to native maximize score','frames':frame_rows},indent=2,allow_nan=False)+'\n')
 (ARCH/'objective_profiles/lateral_yaw_profiles.json').write_text(json.dumps({'ranges':{'lateral_m':[-.30,.30],'yaw_deg':[-.4,.4]},'grid':{'lateral_count':13,'yaw_count':9},'profile_methods':'fixed other DOFs for all 12 prespecified sentinels; nuisance long/z/roll/pitch optimized for one mid sentinel per window','profiles':profile_records},indent=2,allow_nan=False)+'\n')
 (ARCH/'gradient_decomposition/g1_gradient_decomposition.json').write_text(json.dumps([{'frame':x['frame'],'window':x['window'],'pose':p,'gradient':x['evaluations'][p]['G1B'].get('gradient_right_body'),'parts':x['evaluations'][p]['G1B'].get('gradient_decomposition_right_body'),'norm_error':x['evaluations'][p]['G1B'].get('gradient_decomposition_sum_error')} for x in frame_rows for p in x['evaluations']],indent=2,allow_nan=False)+'\n')
 with (ARCH/'objective_profiles/same_pose_objectives.csv').open('w',newline='') as f:
  cols=['frame','event_id','header_ns','window','pose','method','value','gradient_norm_scaled','gradient_descent_vs_gt_correction_cosine','actual_1cm_gt_direction_cost_delta','actual_1cm_gradient_descent_cost_delta','support','support_fraction']
  w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
  for x in frame_rows:
   for pname,ms in x['evaluations'].items():
    for m,z in ms.items():w.writerow({'frame':x['frame'],'event_id':x['event_id'],'header_ns':x['header_ns'],'window':x['window'],'pose':pname,'method':m,**{k:z.get(k) for k in cols[6:]}})
 print('WROTE P2',len(frame_rows),'frames',len(profile_records),'profiles')
if __name__=='__main__':main()
