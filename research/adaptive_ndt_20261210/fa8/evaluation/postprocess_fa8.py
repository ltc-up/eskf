#!/usr/bin/env python3
"""Produce physical-segment, mechanism and figure outputs from FA8 structured tables."""
import csv,json,math
from pathlib import Path
import numpy as np
from scipy.stats import spearmanr,pearsonr
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

BASE=Path('/media/ltc/新加卷/autoeagle');OUT=BASE/'eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16';SRC=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/sim1_ndt_header_scored.csv';LAP=2965.9041534156104

def read(p):
 with Path(p).open(newline='') as f:return list(csv.DictReader(f))
def write(p,rs):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
 if not rs:p.write_text('');return
 with p.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rs for k in r)));w.writeheader();w.writerows(rs)
def circ(x):return (x+np.pi)%(2*np.pi)-np.pi
def finite(x):
 try:v=float(x);return v if np.isfinite(v) else np.nan
 except:return np.nan
def stats(v):
 a=np.asarray(v,float);a=a[np.isfinite(a)]
 return {'n':int(len(a)),'median':float(np.median(a)) if len(a) else None,'p95_abs':float(np.percentile(abs(a),95)) if len(a) else None,'rmse':float(np.sqrt(np.mean(a*a))) if len(a) else None}
def main():
 rows=read(SRC); rows=[r for r in rows if r['ndt_match_valid'].lower()=='true' and r['converged'].lower()=='true']
 for r in rows:
  r['_arc']=finite(r['arc_s_m']);r['_lap']=int(r['_arc']//LAP);r['_phase']=r['_arc']-r['_lap']*LAP;r['_c5']=int(r['_phase']//5);r['_c25']=int(r['_phase']//25);r['_lat']=finite(r['ndt_lateral_error_m']);r['_lon']=finite(r['ndt_longitudinal_error_m']);r['_yaw']=finite(r['ndt_yaw_error_deg']);r['_fit']=finite(r['fitness']);r['_score']=finite(r['score']);r['_speed']=finite(r['speed_mps']);r['_yr']=finite(r['yaw_rate_rad_s']);r['_curv']=finite(r['curvature_inv_m']);r['_alat']=r['_speed']*r['_yr'];b=finite(r['gt_sideslip_beta_deg']);r['_beta']=b if r['_speed']>=1.0 and abs(b)<=30.0 else 0.0
 # Centerline and cross-track position for each route phase cell.
 groups={}
 for r in rows:groups.setdefault(r['_c5'],[]).append(r)
 centers={}
 for c,rr in groups.items():
  yaws=np.array([finite(x['gt_yaw_rad']) for x in rr]);centers[c]=(np.median([finite(x['gt_x']) for x in rr]),np.median([finite(x['gt_y']) for x in rr]),np.angle(np.mean(np.exp(1j*yaws))))
 for r in rows:
  x,y,yaw=centers[r['_c5']];left=np.array([-math.sin(yaw),math.cos(yaw)]);r['_path_lat']=(np.array([finite(r['gt_x']),finite(r['gt_y'])])-np.array([x,y]))@left
 # Same physical location by lap, conditions and scan phase proxy.
 celllap={}
 for r in rows:celllap.setdefault((r['_c25'],r['_lap']),[]).append(r)
 cond=[]
 for (c,l),rr in sorted(celllap.items()):
  cond.append({'phase_bin_25m':c,'phase_center_m':(c+.5)*25,'lap':l,'n_frames':len(rr),
   'ndt_lateral_median_m':float(np.median([r['_lat'] for r in rr])),'ndt_longitudinal_median_m':float(np.median([r['_lon'] for r in rr])),'ndt_yaw_median_deg':float(np.median([r['_yaw'] for r in rr])),
   'speed_median_mps':float(np.median([r['_speed'] for r in rr])),'yaw_rate_median_rad_s':float(np.median([r['_yr'] for r in rr])),
   'curvature_median_inv_m':float(np.median([r['_curv'] for r in rr])),'lateral_accel_proxy_mps2':float(np.median([r['_speed']*r['_yr'] for r in rr])),
   'gt_track_lateral_offset_m':float(np.median([r['_path_lat'] for r in rr])),
   'scan_header_phase_10hz':float(np.angle(np.mean(np.exp(1j*np.array([((int(r['header_ns'])-int(rows[0]['header_ns']))*1e-9 % .1)/.1*2*np.pi for r in rr])))))})
 write(OUT/'motion_vs_spatial_analysis'/'same_location_conditions.csv',cond)
 phase_rows=[]
 for c,rr in sorted(groups.items()):
  bylap={l:xs for (cc,l),xs in _group_rows(rows,lambda r:(r['_c5'],r['_lap'])).items() if cc==c}
  vals=[float(np.median([x['_lat'] for x in xs])) for xs in bylap.values()]
  phase_rows.append({'phase_bin_5m':c,'phase_center_m':(c+.5)*5,'n_laps':len(bylap),'n_frames':len(rr),'ndt_lateral_cross_lap_mean_m':float(np.mean(vals)) if vals else None,'ndt_lateral_cross_lap_sd_m':float(np.std(vals,ddof=1)) if len(vals)>1 else None,
    'ndt_longitudinal_cross_lap_mean_m':float(np.mean([np.median([x['_lon'] for x in xs]) for xs in bylap.values()])) if vals else None,
    'ndt_yaw_cross_lap_mean_deg':float(np.mean([np.median([x['_yaw'] for x in xs]) for xs in bylap.values()])) if vals else None,
    'fitness_cross_lap_mean':float(np.nanmean([np.nanmedian([x['_fit'] for x in xs]) for xs in bylap.values()])) if vals else None})
 write(OUT/'spatial_bias_map'/'spatial_bias_map.csv',phase_rows)
 # Correlation: spatial position predicts bias; fitness/score duplicate? model features availability.
 lat=np.array([r['_lat'] for r in rows]);features={
  'fitness':np.array([r['_fit'] for r in rows]),'score':np.array([r['_score'] for r in rows]),'speed_mps':np.array([r['_speed'] for r in rows]),
  'yaw_rate_rad_s':np.array([r['_yr'] for r in rows]),'curvature_inv_m':np.array([r['_curv'] for r in rows]),'lateral_accel_proxy_mps2':np.array([r['_speed']*r['_yr'] for r in rows]),'gt_sideslip_deg':np.array([finite(r['gt_sideslip_beta_deg']) if r['_speed']>=1 and abs(finite(r['gt_sideslip_beta_deg']))<=30 else 0 for r in rows])}
 correlations=[]
 for name,v in features.items():
  q=np.isfinite(v)&np.isfinite(lat); correlations.append({'feature':name,'n':int(q.sum()),'pearson_signed_lateral':float(pearsonr(v[q],lat[q]).statistic) if q.sum()>2 and np.std(v[q]) else None,'spearman_signed_lateral':float(spearmanr(v[q],lat[q]).statistic) if q.sum()>2 else None,'pearson_abs_lateral':float(pearsonr(v[q],np.abs(lat[q])).statistic) if q.sum()>2 and np.std(v[q]) else None,'spearman_abs_lateral':float(spearmanr(v[q],np.abs(lat[q])).statistic) if q.sum()>2 else None,'finite_fraction':float(q.mean())})
 fit=np.array([r['_fit'] for r in rows]);score=np.array([r['_score'] for r in rows]);corrdup=float(np.nanmax(np.abs(fit-score))) if np.isfinite(fit-score).any() else None
 # Binned calibration by score/fitness. Not a predictive CV model, just association.
 qrows=[]
 for key,v in [('fitness',fit),('score',score)]:
  ok=np.isfinite(v);cuts=np.unique(np.quantile(v[ok],np.linspace(0,1,6)))
  for b in range(max(0,len(cuts)-1)):
   use=ok&(v>=cuts[b])&(v<cuts[b+1] if b<len(cuts)-2 else v<=cuts[b+1]);qrows.append({'metric':key,'quintile':b+1,'lo':float(cuts[b]),'hi':float(cuts[b+1]),'n':int(use.sum()),'lateral_abs_p50_m':float(np.median(abs(lat[use]))),'lateral_abs_p95_m':float(np.percentile(abs(lat[use]),95)),'signed_lateral_median_m':float(np.median(lat[use]))})
 write(OUT/'uncertainty_decomposition'/'fitness_score_error_association.csv',correlations);write(OUT/'uncertainty_decomposition'/'fitness_score_quintiles.csv',qrows)
 # Variance decomposition on phase-by-lap medians; not a calibrated covariance.
 mats={}
 for x in cond:mats.setdefault(x['phase_bin_25m'],{})[x['lap']]=x
 decomposition={}
 for target,key in [('lateral','ndt_lateral_median_m'),('longitudinal','ndt_longitudinal_median_m'),('yaw','ndt_yaw_median_deg')]:
  cellmeans=[];within=[]
  for c,mp in mats.items():
   vs=np.array([float(x[key]) for x in mp.values()]);cellmeans.append(float(np.mean(vs)))
   if len(vs)>1:within.extend((vs-np.mean(vs)).tolist())
  total=np.array([finite(r[{'lateral':'ndt_lateral_error_m','longitudinal':'ndt_longitudinal_error_m','yaw':'ndt_yaw_error_deg'}[target]]) for r in rows]);total=total[np.isfinite(total)]
  spatialvar=float(np.var(cellmeans));betweenvar=float(np.var(within)) if within else None
  decomposition[target]={'all_frame_std':float(np.std(total)),'cross_phase_mean_variance':spatialvar,'within_phase_across_lap_variance':betweenvar,'repeatability_ratio_within_to_total':float(betweenvar/np.var(total)) if betweenvar is not None and np.var(total)>0 else None,'interpretation':'descriptive variance split on one deterministic simulated route; not a physical covariance'}
 # Feature coverage and identifiability: within-place range in 100m and variance inflation from raw correlation matrix.
 corr=np.array([[r['_speed'],r['_yr'],r['_curv'],r['_alat'],r['_beta'],r['_lat']] for r in rows]);corr=np.nan_to_num(corr,nan=0);C=np.corrcoef(corr,rowvar=False);ev=np.linalg.eigvalsh(C);condnum=float(ev.max()/max(ev.min(),1e-12))
 # Segment-level CV; map lookup has no training labels in the held 100m block. B3 is a fixed ridge motion-only diagnostic.
 seg=[]
 for s in sorted({int(r['_phase']//100) for r in rows}):
  te=[r for r in rows if int(r['_phase']//100)==s];tr=[r for r in rows if int(r['_phase']//100)!=s]
  if not te or len(tr)<20:continue
  # Fixed linear ridge with train standardization, same alpha as the registered motion arm.
  keys=['_speed','_yr','_curv','_alat','_beta']
  def X(rs):return np.array([[r[k] for k in keys] for r in rs],float)
  x=X(tr);xt=X(te);mu=x.mean(0);sd=x.std(0);sd[sd<1e-10]=1;z=(x-mu)/sd;zt=(xt-mu)/sd;A=np.column_stack([np.ones(len(z)),z]);P=np.eye(A.shape[1]);P[0,0]=0;P*=1;coef=np.linalg.solve(A.T@A+P,A.T@np.array([r['_lat'] for r in tr]));pm=np.column_stack([np.ones(len(zt)),zt])@coef
  # A spatial 25m exact-bin predictor cannot use held-segment labels; unsupported rows remain zero.
  preds=np.zeros(len(te));support=np.zeros(len(te),bool)
  train_bins={}
  for r in tr:train_bins.setdefault(r['_c25'],[]).append(r['_lat'])
  for i,r in enumerate(te):
   neighbors=[b for b in (r['_c25']-1,r['_c25'],r['_c25']+1) if b in train_bins]
   if neighbors:preds[i]=float(np.median([v for b in neighbors for v in train_bins[b]]));support[i]=True
  for model,pred,sup in [('B0',np.zeros(len(te)),np.ones(len(te),bool)),('B2_space_lookup_no_same_segment_labels',preds,support),('B3_motion_ridge',pm,np.ones(len(te),bool))]:
   e=np.array([r['_lat'] for r in te])-pred;seg.append({'held_100m_segment':s,'phase_start_m':s*100,'phase_end_m':(s+1)*100,'model':model,'n':len(te),'coverage':float(sup.mean()),'abs_p50_m':float(np.median(abs(e))),'abs_p95_m':float(np.percentile(abs(e),95)),'rmse_m':float(np.sqrt(np.mean(e*e)))})
 write(OUT/'cross_segment_prediction.csv',seg)
 (OUT/'uncertainty_decomposition'/'summary.json').write_text(json.dumps({'status':'DIAGNOSTIC_ONLY_NOT_COVARIANCE','fitness_equals_score_max_abs_difference':corrdup,'direction_curvature_available_full_sim1':False,'effective_correspondence_support_available':False,'correspondence_field_all_missing':all(finite(r['correspondences'])<0 for r in rows),'space_block_realign_full_sim1_available':False,'fitness_score_association':correlations,'variance_decomposition':decomposition,'motion_feature_correlation_matrix':C.tolist(),'motion_feature_design_condition_number':condnum,'motion_features':['speed','yaw_rate','signed_curvature','speed*yaw_rate proxy','sideslip (zeroed below 1m/s or invalid wrap)'],'limitations':['score and fitness are exactly duplicated in the archived message export','full-run correspondence support and per-frame direction curvature are unavailable','same-process full-SIM1 block deletion was not performed','GT cross-lap repeatability is not calibrated position covariance']},indent=2,allow_nan=False)+'\n')
 # Identify continuous physical bend segments from route phase median curvature.
 curv={c:float(np.median([r['_curv'] for r in rr])) for c,rr in groups.items()};n=int(math.ceil(LAP/5));active={c for c,v in curv.items() if abs(v)>=.005};runs=[]
 if active:
  starts=[]
  for c in sorted(active):
   if (c-1)%n not in active:starts.append(c)
  for st in starts:
   cells=[];c=st
   while c in active and c not in cells:
    cells.append(c);c=(c+1)%n
   if len(cells)>=3:runs.append(cells)
 bend=[]
 for j,cells in enumerate(runs):
  ps=[phase_rows[c]['ndt_lateral_cross_lap_mean_m'] for c in cells]
  bend.append({'physical_bend_id':j,'phase_start_m':cells[0]*5,'phase_end_m':((cells[-1]+1)%n)*5,'length_m':len(cells)*5,'n_5m_bins':len(cells),'n_laps_median':float(np.median([phase_rows[c]['n_laps'] for c in cells])),'ndt_lateral_bias_median_m':float(np.median(ps)),'ndt_lateral_bias_abs_p50_m':float(np.median(abs(np.asarray(ps))))})
 write(OUT/'spatial_bias_map'/'physical_bend_segments.csv',bend)
 # Figures.
 fig,ax=plt.subplots(figsize=(8,7));xx=np.array([float(x['x_median']) for x in []])
 # Track coordinates from phase cells; lap-repeated GT locations collapse to one phase centroid.
 sx=[];sy=[];sc=[]
 for c,rr in sorted(groups.items()):
  sx.append(float(np.median([float(r['gt_x']) for r in rr])));sy.append(float(np.median([float(r['gt_y']) for r in rr])));sc.append(float(np.median([r['_lat'] for r in rr])))
 im=ax.scatter(sx,sy,c=np.array(sc)*100,s=10,cmap='coolwarm',vmin=-30,vmax=30);ax.set_aspect('equal');ax.set_title('SIM-1 NDT signed lateral error by route phase');ax.set_xlabel('map x (m)');ax.set_ylabel('map y (m)');fig.colorbar(im,ax=ax,label='lateral error (cm)');fig.tight_layout();fig.savefig(OUT/'spatial_bias_map'/'signed_lateral_heatmap.png',dpi=180);plt.close(fig)
 fig,ax=plt.subplots(figsize=(11,4));
 for l in sorted({r['_lap'] for r in rows}):
  rr=sorted([r for r in rows if r['_lap']==l],key=lambda r:r['_phase']);cells={}
  for r in rr:cells.setdefault(r['_c5'],[]).append(r['_lat'])
  ax.plot([(c+.5)*5 for c in cells],[np.median(v)*100 for v in cells.values()],label=f'pass {l}',lw=1)
 ax.axhline(0,color='k',lw=.6);ax.set_xlabel('route phase (m)');ax.set_ylabel('signed lateral error (cm)');ax.legend(ncol=5);ax.set_title('NDT signed error by repeated pass');fig.tight_layout();fig.savefig(OUT/'spatial_bias_map'/'lap_error_overlap.png',dpi=180);plt.close(fig)
 # LOO comparison plot.
 loo=read(OUT/'cross_lap_prediction_summary.csv');fig,axs=plt.subplots(1,3,figsize=(12,4));
 for ax,t in zip(axs,['lateral','longitudinal','yaw']):
  rr=[x for x in loo if x['target']==t];ax.bar(range(len(rr)),[float(x['macro_lap_rmse']) for x in rr]);ax.set_xticks(range(len(rr)),[x['model'].replace('_','\n') for x in rr],rotation=0,fontsize=6);ax.set_title(t);ax.set_ylabel('macro lap RMSE')
 fig.tight_layout();fig.savefig(OUT/'spatial_bias_map'/'loo_prediction_rmse.png',dpi=180);plt.close(fig)
 # summary
 ind=np.array([row for row in C]); summary={'route_phase_cells_5m':len(phase_rows),'physical_bend_segments_abs_curvature_ge_0p005':bend,'within_place_ranges':{'n_100m_segments':len({int(r['_phase']//100) for r in rows}),'median_across_laps_speed_p10p90_range_mps':float(np.median([x['speed_p90_p10'] if 'speed_p90_p10' in x else np.nan for x in []])) if False else None,'median_lateral_path_offset_range_m':float(np.median([np.percentile([r['_path_lat'] for r in rows if int(r['_phase']//100)==s],90)-np.percentile([r['_path_lat'] for r in rows if int(r['_phase']//100)==s],10) for s in {int(r['_phase']//100) for r in rows}]))},'estimate_index':_index_summary(read(OUT/'motion_vs_spatial_analysis'/'estimated_pose_route_index.csv')),'segment_loo_models':_segment_summary(seg),'map_error_bias_variance':decomposition,'fitness_score_are_duplicate':corrdup==0.0,'motion_spatial_identifiability':'correlation matrix and five-pass support are descriptive; route location, speed and curvature may remain confounded; no independent map geometry signal is available for full-route CV'}
 (OUT/'motion_vs_spatial_analysis'/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
 print(json.dumps({'bend_segments':bend,'index':summary['estimate_index'],'segment_loo':summary['segment_loo_models'],'variance':decomposition,'fit_score_equal':corrdup},indent=2,allow_nan=False))

def _group_rows(rows,key):
 d={}
 for r in rows:d.setdefault(key(r),[]).append(r)
 return d
def _index_summary(rows):
 out={}
 for method in sorted({r['method'] for r in rows}):
  rr=[r for r in rows if r['method']==method];e=np.abs([finite(r['phase_error_m']) for r in rr]);out[method]={'n':len(rr),'phase_abs_error_p50_m':float(np.median(e)),'phase_abs_error_p95_m':float(np.percentile(e,95)),'route_distance_p50_m':float(np.median([finite(r['nearest_centerline_distance_m']) for r in rr])),'route_distance_p95_m':float(np.percentile([finite(r['nearest_centerline_distance_m']) for r in rr],95)),'ambiguous_count':sum(r['branch_ambiguous'].lower()=='true' for r in rr),'ambiguous_fraction':float(np.mean([r['branch_ambiguous'].lower()=='true' for r in rr]))}
 return out
def _segment_summary(rows):
 out={}
 for model in sorted({r['model'] for r in rows}):
  rr=[r for r in rows if r['model']==model];out[model]={'n_segments':len(rr),'macro_rmse_m':float(np.mean([float(r['rmse_m']) for r in rr])),'macro_abs_p50_m':float(np.mean([float(r['abs_p50_m']) for r in rr])),'macro_abs_p95_m':float(np.mean([float(r['abs_p95_m']) for r in rr])),'macro_coverage':float(np.mean([float(r['coverage']) for r in rr]))}
 return out
if __name__=='__main__':main()
