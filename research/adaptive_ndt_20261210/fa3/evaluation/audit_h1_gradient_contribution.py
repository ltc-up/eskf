#!/usr/bin/env python3
"""Decompose native NDT and H1's finite-surface modulation gradient at fixed poses."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.native_surface_score import build_components,NativeSurfaceScore
from research.adaptive_ndt_20261210.fa3.optimization.candidates import _pose
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results')
def summary(v):
 v=np.asarray(v);return {'norm':float(np.linalg.norm(v)),'components':v.sum(0).tolist(),'sum_point_norms':float(np.linalg.norm(v,axis=1).sum()),'count':int(len(v))}
def cos(a,b):return float(a@b/(np.linalg.norm(a)*np.linalg.norm(b))) if np.linalg.norm(a)*np.linalg.norm(b)>1e-15 else None
def eval_pose(field,source,t,R,components):
 ids=field._associations(source@R.T+t); ii,jj=np.where(ids>=0); ci=ids[ii,jj]; x=source[ii]@R.T+t;dx=x-field.means[ci];b=np.einsum('nij,nj->ni',field.icov[ci],dx);s=field.amp*np.exp(-.5*field.d2*np.einsum('ni,ni->n',dx,b));gs=-field.d2*s[:,None]*b
 gate=np.ones(len(ii));gg=np.zeros((len(ii),3)); tangent_grad=np.zeros((len(ii),3));plane_hit=np.zeros(len(ii),bool)
 for k,c in enumerate(ci):
  pids=field.patch_ids[c];valid=pids>=0
  if not valid.any():continue
  ids_p=pids[valid];ww=field.patch_weights[c,valid];means=field.patch_mean[ids_p];n=field.patch_normal[ids_p];sig=field.patch_sigma[ids_p];rad=field.patch_radius[ids_p];dd=x[k]-means;r=np.einsum('ki,ki->k',dd,n);v=dd-r[:,None]*n;u=np.einsum('ki,ki->k',v,v)/(rad*rad);inside=u<1;h=np.where(inside,(1-u)**2,0);gh=np.where(inside[:,None],(-4*(1-u)/(rad*rad))[:,None]*v,0);f=np.exp(-.5*(r/sig)**2*h);gf=-f[:,None]*(r*h/sig**2)[:,None]*n-.5*f[:,None]*(r/sig)[:,None]**2*gh;sw=ww.sum();gate[k]=float(ww@f/sw);gg[k]=ww@gf/sw;plane_hit[k]=gate[k]<1-1e-12
  # signed tangent part of surface-gate derivative only; averaged with same component weights
  if len(ids_p):
   nd=np.sum((ww[:,None]*n),axis=0);nn=nd/max(np.linalg.norm(nd),1e-15);tangent_grad[k]=gg[k]-nn*(nn@gg[k])
 total=gs*gate[:,None]+s[:,None]*gg;atten=(gate-1)[:,None]*gs;surface=s[:,None]*gg
 return {'native_pair_score_gradient':gs,'h1_pair_score_gradient':total,'attenuation_increment':atten,'surface_gate_gradient':surface,'gate':gate,'tangent_gate_gradient':s[:,None]*tangent_grad,'plane_hit':plane_hit}
def main():
 events=json.load(open(OUT/'candidate_alignments.json'))['events'];out=[]
 for e in events:
  nd=json.load(open(ARCH/'native'/f"native_{e['dataset'].lower()}_{e['frame']}.json"));src=ioimpl.read_pcd_xyz(nd['source_path']);tar=ioimpl.read_pcd_xyz(nd['map_path']);comps,_=build_components(tar);field=NativeSurfaceScore(nd,comps,src);seedt=np.array(e['seed_xyz']);seedR=Rotation.from_quat(e['seed_qxyzw']).as_matrix();native_pose=nd['native_pose']; poses=[]
  for name,t,R in [('N0_terminal',np.asarray(native_pose['xyz']),Rotation.from_quat(native_pose['qxyzw']).as_matrix()),('N2_terminal',np.asarray(e['fits']['N2']['pose_xyz']),Rotation.from_quat(e['fits']['N2']['pose_qxyzw']).as_matrix())]:
   v=eval_pose(field,src,t,R,comps); gn=v['native_pair_score_gradient']; gh=v['h1_pair_score_gradient']; inc=v['attenuation_increment']+v['surface_gate_gradient']; surf=v['surface_gate_gradient']; tangent=v['tangent_gate_gradient']; poses.append({'pose':name,'native_gradient':summary(gn),'h1_gradient':summary(gh),'increment_gradient':summary(inc),'finite_surface_term':summary(surf),'tangential_surface_term':summary(tangent),'native_vs_full_cosine':cos(gn.sum(0),gh.sum(0)),'native_vs_increment_cosine':cos(gn.sum(0),inc.sum(0)),'finite_surface_vs_native_cosine':cos(gn.sum(0),surf.sum(0)),'modulated_pair_count':int(v['plane_hit'].sum()),'native_pairs':len(v['gate']),'modulated_pair_fraction':float(v['plane_hit'].mean()),'mean_gate':float(v['gate'].mean()),'minimum_gate':float(v['gate'].min())})
  out.append({'dataset':e['dataset'],'frame':e['frame'],'poses':poses})
 (OUT/'h1_gradient_contributions.json').write_text(json.dumps({'classification':'DIAGNOSTIC_ONLY','gradient_semantics':'map-coordinate gradient of maximized score, summed over DIRECT7 pairs; tangent gate gradient uses weighted mean normal per Gaussian only as descriptive projection','events':out},indent=2)+'\n')
if __name__=='__main__':main()
