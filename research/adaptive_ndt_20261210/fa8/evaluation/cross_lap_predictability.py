#!/usr/bin/env python3
"""Requalify SIM-1 repeated-route bias and leave-one-lap offline prediction."""
from __future__ import annotations
import csv, json, math, hashlib
from pathlib import Path
import numpy as np
from scipy.stats import pearsonr, spearmanr

BASE=Path('/media/ltc/新加卷/autoeagle')
SRC=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/sim1_ndt_header_scored.csv'
OLDPAIRS=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/lap_phase_repeatability.csv'
OUT=BASE/'eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16'
LAP_M=2965.9041534156104
PAIR_BIN_M=5.0
MODEL_BIN_M=25.0
BOOT=1000
RNG_SEED=20261216


def read(path):
    with Path(path).open(newline='') as f: return list(csv.DictReader(f))
def write(path, rows):
    path=Path(path); path.parent.mkdir(parents=True,exist_ok=True)
    if not rows: path.write_text(''); return
    keys=list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
def fnum(r,k,default=np.nan):
    try:
        x=float(r[k]); return x if np.isfinite(x) else default
    except (KeyError,TypeError,ValueError): return default
def circ(a): return (a+np.pi)%(2*np.pi)-np.pi
def metric(y, p):
    y=np.asarray(y,float);p=np.asarray(p,float);ok=np.isfinite(y)&np.isfinite(p); y=y[ok];p=p[ok]
    e=y-p
    if not len(y): return {'n':0,'coverage':0.0}
    return {'n':int(len(y)),'coverage':float(len(y)/max(1,len(ok) and np.asarray(y).size or 1)),
      'signed_bias_median':float(np.median(e)),'abs_p50':float(np.median(np.abs(e))),
      'abs_p95':float(np.percentile(np.abs(e),95)),'rmse':float(np.sqrt(np.mean(e*e)))}
def safe_corr(a,b,method):
    a=np.asarray(a,float);b=np.asarray(b,float);q=np.isfinite(a)&np.isfinite(b);a=a[q];b=b[q]
    if len(a)<3 or np.std(a)==0 or np.std(b)==0:return None
    return float((pearsonr(a,b).statistic if method=='pearson' else spearmanr(a,b).statistic))
def wrapbin(b,n): return int(b)%int(n)
def ridge_fit(X,y,alpha=1.0):
    X=np.asarray(X,float);y=np.asarray(y,float)
    mu=X.mean(0); sd=X.std(0);sd[sd<1e-10]=1.0; Z=(X-mu)/sd
    A=np.column_stack([np.ones(len(Z)),Z]); P=np.eye(A.shape[1])*alpha;P[0,0]=0
    beta=np.linalg.solve(A.T@A+P,A.T@y)
    return (mu,sd,beta)
def ridge_pred(model,X):
    mu,sd,beta=model;Z=(np.asarray(X,float)-mu)/sd
    return np.column_stack([np.ones(len(Z)),Z])@beta


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    rows=read(SRC); old=read(OLDPAIRS)
    rows=[r for r in rows if r.get('ndt_match_valid','').lower()=='true' and r.get('converged','').lower()=='true']
    # The archived scored file's lateral/longitudinal coordinates are scan-Header GT-frame errors.
    for r in rows:
        arc=fnum(r,'arc_s_m');r['_arc']=arc;r['_lap']=int(math.floor(arc/LAP_M));r['_phase']=arc-r['_lap']*LAP_M
        r['_cell5']=int(math.floor(r['_phase']/PAIR_BIN_M));r['_cell25']=int(math.floor(r['_phase']/MODEL_BIN_M))
        r['_lat']=fnum(r,'ndt_lateral_error_m');r['_lon']=fnum(r,'ndt_longitudinal_error_m');r['_yaw']=fnum(r,'ndt_yaw_error_deg')
        r['_speed']=fnum(r,'speed_mps');r['_yr']=fnum(r,'yaw_rate_rad_s');r['_curv']=fnum(r,'curvature_inv_m')
        # atan2(v_body_y, v_body_x) is undefined as a sideslip proxy near rest;
        # FA7-R's serialized value can wrap to ~180 deg there. Freeze it to zero
        # below 1 m/s rather than feeding a numerical heading into motion CV.
        beta=fnum(r,'gt_sideslip_beta_deg');r['_beta']=beta if r['_speed']>=1.0 and abs(beta)<=30.0 else 0.0
        r['_xy']=fnum(r,'ndt_xy_error_m');r['_fit']=fnum(r,'fitness');r['_score']=fnum(r,'score')
        r['_header']=int(r['header_ns']);r['_oid']=int(r['observation_id'])
        # Signed lateral acceleration proxy, not a direct accelerometer measurement.
        r['_alat']=r['_speed']*r['_yr']
        r['_class']=('high_speed_bend' if r['_speed']>=25 and abs(r['_curv'])>=.005 else
                     'ordinary_bend' if r['_speed']>=10 and abs(r['_curv'])>=.005 else
                     'straight' if r['_speed']>=10 and abs(r['_curv'])<.002 else
                     'slow_or_transition')
    laps=sorted({r['_lap'] for r in rows}); n5=int(math.ceil(LAP_M/PAIR_BIN_M)); n25=int(math.ceil(LAP_M/MODEL_BIN_M))

    # Rebuild per-lap physical phase-cell observations; no within-cell frames treated as independent.
    bylc={}
    for r in rows: bylc.setdefault((r['_lap'],r['_cell5']),[]).append(r)
    cell_lap=[]
    for (lap,cell),rr in sorted(bylc.items()):
        rr=[r for r in rr if np.isfinite(r['_lat'])]
        if not rr:continue
        cell_lap.append({'lap':lap,'phase_bin_5m':cell,'phase_center_m':(cell+.5)*5,
          'n_frames':len(rr),'header_start_ns':min(r['_header'] for r in rr),'header_end_ns':max(r['_header'] for r in rr),
          'x_median':float(np.median([fnum(r,'gt_x') for r in rr])),'y_median':float(np.median([fnum(r,'gt_y') for r in rr])),
          'yaw_median_rad':float(np.median([fnum(r,'gt_yaw_rad') for r in rr])),
          'lat_median':float(np.median([r['_lat'] for r in rr])),'lon_median':float(np.median([r['_lon'] for r in rr])),
          'yaw_error_median_deg':float(np.median([r['_yaw'] for r in rr])),
          'speed_median':float(np.median([r['_speed'] for r in rr])), 'yaw_rate_median':float(np.median([r['_yr'] for r in rr])),
          'curvature_median':float(np.median([r['_curv'] for r in rr])), 'lateral_accel_proxy_mps2':float(np.median([r['_alat'] for r in rr])),
          'fitness_median':float(np.median([r['_fit'] for r in rr if np.isfinite(r['_fit'])])) if any(np.isfinite(r['_fit']) for r in rr) else np.nan})
    write(OUT/'spatial_bias_map'/'phase_lap_cells.csv',cell_lap)

    # Audit old 3142 pair sample: physical cells, lap combinations and endpoint reuse.
    pair=[]
    for r in old:
        try:
            a=float(r['ndt_lateral_a_m']);b=float(r['ndt_lateral_b_m']);cell=int(r['route_phase_bin_5m']);la=int(r['lap_a']);lb=int(r['lap_b'])
            if not np.isfinite(a+b):continue
            pair.append({'cell':cell,'la':la,'lb':lb,'a':a,'b':b,'delta':b-a,'ha':int(r['header_a_ns']),'hb':int(r['header_b_ns']),
                         'speed_a':fnum(r,'speed_a_mps'),'speed_b':fnum(r,'speed_b_mps'),'yr_a':fnum(r,'yaw_rate_a_rad_s'),'yr_b':fnum(r,'yaw_rate_b_rad_s')})
        except (KeyError,ValueError):continue
    ncell=len({p['cell'] for p in pair}); per_cell={}
    for p in pair:per_cell.setdefault(p['cell'],[]).append(p)
    per_lappair={}
    for p in pair:per_lappair.setdefault((p['la'],p['lb']),[]).append(p)
    head_use={}
    for p in pair:head_use[p['ha']]=head_use.get(p['ha'],0)+1;head_use[p['hb']]=head_use.get(p['hb'],0)+1
    def pairstats(pp):
        if not pp:return {'n_pairs':0}
        aa=np.array([p['a'] for p in pp]);bb=np.array([p['b'] for p in pp]);dd=bb-aa
        return {'n_pairs':len(pp),'same_sign_rate':float(np.mean(np.sign(aa)==np.sign(bb))),
          'sign_positive_rate_a':float(np.mean(aa>0)),'sign_negative_rate_a':float(np.mean(aa<0)),
          'sign_positive_rate_b':float(np.mean(bb>0)),'sign_negative_rate_b':float(np.mean(bb<0)),
          'pearson':safe_corr(aa,bb,'pearson'),'spearman':safe_corr(aa,bb,'spearman'),
          'signed_delta_mean_cm':float(np.mean(dd)*100),'signed_delta_median_cm':float(np.median(dd)*100),
          'abs_delta_p50_cm':float(np.median(np.abs(dd))*100),'abs_delta_p95_cm':float(np.percentile(np.abs(dd),95)*100),
          'abs_lateral_lt1cm_either_fraction':float(np.mean((np.abs(aa)<.01)|(np.abs(bb)<.01)))}
    observed=pairstats(pair)
    nonzero=[p for p in pair if abs(p['a'])>=.01 and abs(p['b'])>=.01]
    cell_equal=[]
    for c,pp in per_cell.items():
        s=pairstats(pp);cell_equal.append(s)
    # Equal-cell association is computed across per-cell visit means. Averaging
    # per-cell correlations is undefined for cells with only two visits and is
    # not a meaningful physical-bin equal-weight statistic.
    cell_a=np.array([np.median([p['a'] for p in pp]) for _,pp in sorted(per_cell.items())])
    cell_b=np.array([np.median([p['b'] for p in pp]) for _,pp in sorted(per_cell.items())])
    cell_delta=np.array([np.median([abs(p['delta']) for p in pp]) for _,pp in sorted(per_cell.items())])
    cell_equal_summary={'same_sign_rate':float(np.mean([np.mean([np.sign(p['a'])==np.sign(p['b']) for p in pp]) for pp in per_cell.values()])),
      'pearson':safe_corr(cell_a,cell_b,'pearson'),'spearman':safe_corr(cell_a,cell_b,'spearman'),
      'signed_delta_mean_cm':float(np.mean([np.mean([p['delta'] for p in pp]) for pp in per_cell.values()])*100),
      'signed_delta_median_cm':float(np.median([np.median([p['delta'] for p in pp]) for pp in per_cell.values()])*100),
      'abs_delta_p50_cm':float(np.median(cell_delta)*100),'abs_delta_p95_cm':float(np.percentile(cell_delta,95)*100)}
    lap_equal=[]
    for lp,pp in per_lappair.items():lap_equal.append(pairstats(pp))
    lap_equal_summary={k:float(np.nanmean([s[k] for s in lap_equal if s.get(k) is not None])) for k in ('same_sign_rate','pearson','spearman','signed_delta_mean_cm','abs_delta_p50_cm','abs_delta_p95_cm')}
    cell_audit=[]
    for c,pp in sorted(per_cell.items()):
        lps=sorted({p['la'] for p in pp}|{p['lb'] for p in pp})
        cell_audit.append({'phase_bin_5m':c,'phase_center_m':(c+.5)*5,'n_laps':len(lps),'laps':';'.join(map(str,lps)),
          'n_cross_lap_pairs':len(pp),'n_unique_visit_headers':len({p['ha'] for p in pp}|{p['hb'] for p in pp}),
          'max_pairs_reusing_one_header':max([sum(p['ha']==h or p['hb']==h for p in pp) for h in {p['ha'] for p in pp}|{p['hb'] for p in pp}] or [0]),
          **pairstats(pp)})
    write(OUT/'spatial_bias_map'/'pair_bin_audit.csv',cell_audit)

    # Random-location control: same lap pair and coarse operating condition, phase at least 200m apart.
    rng=np.random.default_rng(RNG_SEED)
    cells_by_lp={}
    for x in cell_lap:cells_by_lp.setdefault(x['lap'],{})[x['phase_bin_5m']]=x
    candidates=[]
    for (la,lb),pp in per_lappair.items():
        da=cells_by_lp.get(la,{});db=cells_by_lp.get(lb,{})
        for ca,ra in da.items():
            for cb,rb in db.items():
                phase_gap=min((ca-cb)%n5,(cb-ca)%n5)*5
                if phase_gap<200:continue
                if abs(ra['speed_median']-rb['speed_median'])>5.0:continue
                if abs(abs(ra['curvature_median'])-abs(rb['curvature_median']))>.005:continue
                candidates.append({'cell':ca,'la':la,'lb':lb,'a':ra['lat_median'],'b':rb['lat_median'],'delta':rb['lat_median']-ra['lat_median'],'ha':ra['header_start_ns'],'hb':rb['header_start_ns'],'speed_a':ra['speed_median'],'speed_b':rb['speed_median'],'yr_a':ra['yaw_rate_median'],'yr_b':rb['yaw_rate_median'],'other_cell':cb})
    random_control=[]
    if candidates:
        ids=rng.choice(len(candidates),size=min(max(len(pair),1000),len(candidates)),replace=len(candidates)<len(pair))
        random_control=[candidates[int(i)] for i in ids]
    # Quarter-loop circular phase shift control, keeping lap pair and real observations.
    shifted=[]; shift_bins=int(round((LAP_M*.25)/5.0))
    for p in pair:
        cb=(p['cell']+shift_bins)%n5;ra=cells_by_lp.get(p['la'],{}).get(p['cell']);rb=cells_by_lp.get(p['lb'],{}).get(cb)
        if ra is None or rb is None:continue
        shifted.append({'cell':p['cell'],'la':p['la'],'lb':p['lb'],'a':ra['lat_median'],'b':rb['lat_median'],'delta':rb['lat_median']-ra['lat_median'],'ha':ra['header_start_ns'],'hb':rb['header_start_ns'],'speed_a':ra['speed_median'],'speed_b':rb['speed_median'],'yr_a':ra['yaw_rate_median'],'yr_b':rb['yaw_rate_median']})
    # circular phase-shuffled LOO negative control is generated fold-wise below.

    # Route features for LOO model; no testing-fold target values enter model fitting.
    feature_names=['speed_z','yaw_rate_rad_s','signed_curvature_inv_m','lat_accel_proxy_mps2','sideslip_deg']
    def feature(r):return np.array([r['_speed'],r['_yr'],r['_curv'],r['_alat'],r['_beta']],float)
    def spatial_predict(train, tests, target, phase_key='_cell25', random_map=None):
        bins={};bin_laps={}
        for r in train:
            b=int(r[phase_key]);b=random_map.get(b,b) if random_map else b
            bins.setdefault(b,[]).append(r[target]);bin_laps.setdefault(b,set()).add(int(r['_lap']))
        pred=[];supported=[]
        for r in tests:
            b=int(r[phase_key]);b=random_map.get(b,b) if random_map else b
            vals=[];laps=set()
            for off in (-1,0,1):
                bb=(b+off)%n25
                if bb in bins:
                    vals+=bins[bb]
                    laps.update(bin_laps.get(bb,set()))
            good=len(laps)>=2 and bool(vals)
            pred.append(float(np.median(vals)) if good else 0.0);supported.append(good)
        return np.asarray(pred),np.asarray(supported,bool)
    def features(rows_):return np.vstack([feature(r) for r in rows_])
    prediction=[];foldrows=[];fold_cell=[];fold_segment=[]
    for held in laps:
        tr=[r for r in rows if r['_lap']!=held and np.isfinite(r['_lat']+r['_lon']+r['_yaw']+np.sum(feature(r)))]
        te=[r for r in rows if r['_lap']==held and np.isfinite(r['_lat']+r['_lon']+r['_yaw']+np.sum(feature(r)))]
        if not te:continue
        for target,name in (('_lat','lateral'),('_lon','longitudinal'),('_yaw','yaw')):
            ytr=np.array([r[target] for r in tr]);yte=np.array([r[target] for r in te]);Xtr=features(tr);Xte=features(te)
            globalp=np.full(len(te),float(np.median(ytr)))
            sp,ss=spatial_predict(tr,te,target)
            mm=ridge_fit(Xtr,ytr,alpha=1.0);mp=ridge_pred(mm,Xte)
            # Cross-fit spatial residuals by training lap to avoid using each row in its own bin estimate.
            resid=np.zeros(len(tr));validres=np.zeros(len(tr),bool)
            for innerlap in sorted({r['_lap'] for r in tr}):
                itr=[r for r in tr if r['_lap']!=innerlap]; iva=[i for i,r in enumerate(tr) if r['_lap']==innerlap]
                irows=[tr[i] for i in iva]
                ip,isup=spatial_predict(itr,irows,target)
                resid[iva]=np.array([r[target] for r in irows])-ip
                validres[iva]=True
            if np.count_nonzero(validres)>=max(20,Xtr.shape[1]+2):
                mr=ridge_fit(Xtr[validres],resid[validres],alpha=1.0)
                bp=sp+ridge_pred(mr,Xte)
            else:bp=sp.copy()
            # Fixed random permutation of spatial bin labels; train and query share the same map.
            perm=rng.permutation(n25);rmap={i:int(perm[i]) for i in range(n25)}
            npred,nsup=spatial_predict(tr,te,target,random_map=rmap)
            models={'B0_no_correction':(np.zeros(len(te)),np.ones(len(te),bool)),
              'B1_train_global_median':(globalp,np.ones(len(te),bool)),
              'B2_spatial_25m_median':(sp,ss),
              'B3_motion_ridge':(mp,np.ones(len(te),bool)),
              'B4_spatial_plus_motion_residual':(bp,ss),
              'B5_randomized_spatial_phase':(npred,nsup)}
            for model,(pr,support) in models.items():
                for j,r in enumerate(te):
                    prediction.append({'held_lap':held,'observation_id':r['_oid'],'header_ns':r['_header'],'arc_s_m':r['_arc'],'route_phase_m':r['_phase'],'phase_bin_25m':r['_cell25'],'road_class':r['_class'],'target':name,'model':model,
                       'observed_error':r[target],'predicted_bias':float(pr[j]),'corrected_error':float(r[target]-pr[j]),'supported':bool(support[j]),'coverage_denominator_included':True,
                       'speed_mps':r['_speed'],'yaw_rate_rad_s':r['_yr'],'curvature_inv_m':r['_curv'],'fitness':r['_fit'],'score':r['_score']})
            for model,(pr,support) in models.items():
                e=yte-pr;foldrows.append({'held_lap':held,'target':name,'model':model,'n_test':len(te),'support_count':int(support.sum()),'coverage':float(support.mean()),'signed_error_bias_median':float(np.median(e)),'abs_p50':float(np.median(np.abs(e))),'abs_p95':float(np.percentile(np.abs(e),95)),'rmse':float(np.sqrt(np.mean(e*e)))})
            # 100m route segments carry only held-out outcomes; keep all segments including unsupported.
            byseg={}
            for j,r in enumerate(te):byseg.setdefault(int(r['_phase']//100),[]).append((r,j))
            for seg,items in byseg.items():
                for model,(pr,support) in models.items():
                    yy=np.array([r[target] for r,j in items]);pp=np.array([pr[j] for r,j in items]);ee=yy-pp
                    fold_segment.append({'held_lap':held,'segment_100m':seg,'target':name,'model':model,'n':len(items),'coverage':float(np.mean([support[j] for r,j in items])),'abs_p50':float(np.median(np.abs(ee))),'abs_p95':float(np.percentile(np.abs(ee),95)),'rmse':float(np.sqrt(np.mean(ee*ee)))})
    write(OUT/'cross_lap_prediction.csv',prediction)
    write(OUT/'cross_lap_prediction_by_lap.csv',foldrows)
    write(OUT/'cross_lap_prediction_by_segment.csv',fold_segment)

    # Macro summaries across held laps and route/condition categories.
    loo_summary=[]
    for (target,model),pp in _group(prediction,lambda x:(x['target'],x['model'])):
        lapsum=[]
        for lap in sorted({int(x['held_lap']) for x in pp}):
            rr=[x for x in pp if int(x['held_lap'])==lap];e=np.array([float(x['corrected_error']) for x in rr])
            lapsum.append({'lap':lap,'n':len(rr),'coverage':np.mean([str(x['supported']).lower()=='true' for x in rr]),'abs_p50':np.median(np.abs(e)),'abs_p95':np.percentile(np.abs(e),95),'rmse':np.sqrt(np.mean(e*e))})
        loo_summary.append({'target':target,'model':model,'n_laps':len(lapsum),'macro_lap_coverage':float(np.mean([x['coverage'] for x in lapsum])) if lapsum else np.nan,
          'macro_lap_abs_p50':float(np.mean([x['abs_p50'] for x in lapsum])) if lapsum else np.nan,'macro_lap_abs_p95':float(np.mean([x['abs_p95'] for x in lapsum])) if lapsum else np.nan,'macro_lap_rmse':float(np.mean([x['rmse'] for x in lapsum])) if lapsum else np.nan})
    write(OUT/'cross_lap_prediction_summary.csv',loo_summary)
    byclass=[]
    for (target,model,cl),pp in _group(prediction,lambda x:(x['target'],x['model'],x['road_class'])):
        vals=np.array([float(x['corrected_error']) for x in pp]); byclass.append({'target':target,'model':model,'road_class':cl,'n_rows':len(pp),'n_laps':len({int(x['held_lap']) for x in pp}),'coverage':float(np.mean([str(x['supported']).lower()=='true' for x in pp])),'signed_bias_median':float(np.median(vals)),'abs_p50':float(np.median(np.abs(vals))),'abs_p95':float(np.percentile(np.abs(vals),95)),'rmse':float(np.sqrt(np.mean(vals*vals)))})
    write(OUT/'cross_lap_prediction_by_class.csv',byclass)

    # Feature correlation and within-place / matched-condition support diagnostics.
    featkeys=['_speed','_yr','_curv','_alat','_beta','_lat','_lon','_yaw','_fit']
    arr=np.array([[r[k] for k in featkeys] for r in rows],float); corr=np.corrcoef(np.nan_to_num(arr,nan=0.0),rowvar=False)
    corr_rows=[{'feature':a,**{b:float(corr[i,j]) for j,b in enumerate(featkeys)}} for i,a in enumerate(featkeys)]
    write(OUT/'motion_vs_spatial_analysis'/'correlation_matrix.csv',corr_rows)
    # Same-place within-lap ranges at 100m phase blocks versus same-condition different places.
    place=[]
    for seg in sorted({int(r['_phase']//100) for r in rows}):
        rr=[r for r in rows if int(r['_phase']//100)==seg]
        place.append({'phase_segment_100m':seg,'n_frames':len(rr),'n_laps':len({r['_lap'] for r in rr}),
          'speed_p10_p90_range':float(np.percentile([r['_speed'] for r in rr],90)-np.percentile([r['_speed'] for r in rr],10)),
          'yaw_rate_p10_p90_range':float(np.percentile([r['_yr'] for r in rr],90)-np.percentile([r['_yr'] for r in rr],10)),
          'curvature_abs_p10_p90_range':float(np.percentile([abs(r['_curv']) for r in rr],90)-np.percentile([abs(r['_curv']) for r in rr],10)),
          'lateral_path_gt_p10_p90_range_m':float(np.percentile([fnum(r,'gt_y') for r in rr],90)-np.percentile([fnum(r,'gt_y') for r in rr],10)),
          'lateral_error_std_m':float(np.std([r['_lat'] for r in rr]))})
    write(OUT/'motion_vs_spatial_analysis'/'within_place_condition_ranges.csv',place)

    # Scan Header phase proxy only; per-ray acquisition time is unavailable in this dataset.
    scan_phase=[]
    for cell,rr in _group(rows,lambda r:r['_cell5']):
        ph=np.array([((r['_header']*1e-9)%0.1)/0.1*2*np.pi for r in rr])
        z=np.mean(np.exp(1j*ph));scan_phase.append({'phase_bin_5m':cell,'n_headers':len(rr),'header_10hz_phase_concentration':float(abs(z)),'header_10hz_phase_mean_rad':float(np.angle(z)) if abs(z)>0 else np.nan,'per_ray_timing_available':False})
    write(OUT/'motion_vs_spatial_analysis'/'scan_header_phase.csv',scan_phase)

    # Estimate-pose route-index diagnostic: nearest unique GT centerline phase with heading ambiguity.
    center=[]
    for cell,rr in _group(rows,lambda r:r['_cell5']):
        center.append({'cell':cell,'x':np.median([fnum(r,'gt_x') for r in rr]),'y':np.median([fnum(r,'gt_y') for r in rr]),'yaw':np.angle(np.mean(np.exp(1j*np.array([fnum(r,'gt_yaw_rad') for r in rr])))),'phase':(cell+.5)*5})
    cp=np.array([[x['x'],x['y']] for x in center]); cy=np.array([x['yaw'] for x in center]); cph=np.array([x['phase'] for x in center])
    idx_rows=[]
    for r in rows:
        yaw=float(r['gt_yaw_rad']);fwd=np.array([math.cos(yaw),math.sin(yaw)]);left=np.array([-fwd[1],fwd[0]])
        gtxy=np.array([fnum(r,'gt_x'),fnum(r,'gt_y')]); ndtxy=gtxy+r['_lon']*fwd+r['_lat']*left
        seedxy=gtxy+fnum(r,'seed_longitudinal_error_m')*fwd+fnum(r,'seed_lateral_error_m')*left
        for method,qxy,qyaw in [('NDT_match_xy',ndtxy,yaw+math.radians(r['_yaw'])),('nearest_header_seed_xy',seedxy,yaw+math.radians(fnum(r,'seed_yaw_error_deg')) )]:
            d=np.linalg.norm(cp-qxy[None,:],axis=1); hd=np.abs(circ(cy-qyaw)); elig=np.flatnonzero(hd<=math.pi/4)
            if not len(elig): elig=np.arange(len(d))
            order=elig[np.argsort(d[elig])];i=int(order[0]);second=float(d[order[1]]) if len(order)>1 else np.inf
            phase_err=float(circ((cph[i]/LAP_M*2*np.pi)-(r['_phase']/LAP_M*2*np.pi))*LAP_M/(2*np.pi))
            idx_rows.append({'observation_id':r['_oid'],'header_ns':r['_header'],'method':method,'query_phase_m':r['_phase'],'estimated_index_phase_m':float(cph[i]),'phase_error_m':phase_err,'nearest_centerline_distance_m':float(d[i]),'second_distance_m':second,'branch_ambiguous':bool(len(order)>1 and second-d[i]<.5 and abs(circ((cph[order[1]]-cph[i])/LAP_M*2*np.pi))*LAP_M>25),'uses_gt_centerline_geometry':True})
    write(OUT/'motion_vs_spatial_analysis'/'estimated_pose_route_index.csv',idx_rows)

    # Pair/control and cross validation summary JSON.
    controls={'observed_pair_weighted':observed,'observed_after_excluding_abs_error_lt1cm':pairstats(nonzero),
      'physical_cell_equal_weighted':cell_equal_summary,'lap_pair_equal_weighted':lap_equal_summary,
      'random_same_condition_different_phase':pairstats(random_control),'quarter_loop_phase_shift':pairstats(shifted),
      'counts':{'old_pairs':len(old),'unique_physical_5m_bins':ncell,'unique_lap_pairs':len(per_lappair),'laps_in_scored':laps,
                'unique_endpoint_headers':len(head_use),'endpoint_header_use_median':float(np.median(list(head_use.values()))) if head_use else 0,
                'endpoint_header_use_max':max(head_use.values()) if head_use else 0,
                'max_pairs_per_phase_cell':max(map(len,per_cell.values())) if per_cell else 0,
                'phase_cells_with_2_or_more_laps':sum(int(x['n_laps']>=2) for x in cell_audit),
                'random_control_candidate_count':len(candidates),'random_control_samples':len(random_control),'quarter_shift_samples':len(shifted),
                'near_zero_abs_lt1cm_pair_count':len(pair)-len(nonzero),'5m_bins_on_route':n5,'25m_bins_on_route':n25},
      'bootstrap':{'method':'100m contiguous route-phase blocks with replacement; lap-cluster resampling secondary','replicates':BOOT,'seed':RNG_SEED,'limitations':'only five repeated passes; intervals describe this deterministic simulation route, not independent maps'} }
    controls['block_bootstrap_100m_ci']=block_boot(pair,BOOT,RNG_SEED)
    controls['lap_resample_ci']=lap_boot(pair,BOOT,RNG_SEED)
    (OUT/'cross_lap_repeatability.json').write_text(json.dumps(controls,indent=2,allow_nan=False)+'\n')
    # Data-derived machine qualification.
    valid_rows=len(rows);unique_oid=len({r['_oid'] for r in rows});exact_prior=sum(r.get('prior_event_join','').lower()=='true' and int(r.get('prior_event_id') or -1)>=0 for r in rows)
    gate={'source_rows':len(read(SRC)),'valid_converged_unique_observations':valid_rows,'unique_observation_ids':unique_oid,'unique_scan_headers':len({r['_header'] for r in rows}),
       'exact_prior_rows':exact_prior,'old_pair_rows':len(old),'old_pair_unique_phase_bins':ncell,'leave_one_lap_folds':len(laps),
       'all_valid_rows_have_unique_identity':unique_oid==valid_rows and len({r['_header'] for r in rows})==valid_rows,
       'all_valid_rows_exact_prior_joined':exact_prior==valid_rows,
       'source_seed_semantics':'configured nearest /localization/eskf/seed_odom Header lookup; not exact consumer Seed for full run',
       'route_length_source':'FA7-R repeated-visit median 70-90 s lag; fixed from preexisting 1302 recurrence support pairs',
       'route_identity':'trajectory-derived same simulation route, GT-phase oracle for LOO; no independent physical track'}
    (OUT/'cross_lap_prediction_qualification.json').write_text(json.dumps(gate,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'pair_counts':controls['counts'],'observed':observed,'equal_cell':cell_equal_summary,'random':controls['random_same_condition_different_phase'],'shift':controls['quarter_loop_phase_shift'],'loo_models':loo_summary},indent=2,allow_nan=False))


def _group(xs,key):
    d={}
    for x in xs:d.setdefault(key(x),[]).append(x)
    return d.items()
def block_boot(pairs,n,seed):
    if not pairs:return {}
    rng=np.random.default_rng(seed); blocks={}
    for p in pairs:blocks.setdefault(int(p['cell']*5//100),[]).append(p)
    ids=sorted(blocks);out=[]
    for _ in range(n):
        take=rng.choice(ids,size=len(ids),replace=True); pp=[p for b in take for p in blocks[int(b)]]
        s=pair_metric_array(pp);out.append(s)
    return {k:[float(np.nanpercentile([x[k] for x in out if x.get(k) is not None],2.5)),float(np.nanpercentile([x[k] for x in out if x.get(k) is not None],97.5))] for k in ('same_sign_rate','abs_delta_p50_cm','abs_delta_p95_cm','pearson')}
def pair_metric_array(pp):
    aa=np.array([x['a'] for x in pp]);bb=np.array([x['b'] for x in pp]);dd=bb-aa
    return {'same_sign_rate':float(np.mean(np.sign(aa)==np.sign(bb))),'abs_delta_p50_cm':float(np.median(np.abs(dd))*100),'abs_delta_p95_cm':float(np.percentile(np.abs(dd),95)*100),'pearson':safe_corr(aa,bb,'pearson')}
def lap_boot(pairs,n,seed):
    laps=sorted({p['la'] for p in pairs}|{p['lb'] for p in pairs});rng=np.random.default_rng(seed+1);out=[]
    for _ in range(n):
        draw=rng.choice(laps,len(laps),replace=True);mult={x:int(np.sum(draw==x)) for x in laps};pp=[]
        for p in pairs:
            weight=mult[p['la']]*mult[p['lb']]
            pp.extend([p]*weight)
        if len(pp):out.append(pair_metric_array(pp))
    return {k:[float(np.nanpercentile([x[k] for x in out if x.get(k) is not None],2.5)),float(np.nanpercentile([x[k] for x in out if x.get(k) is not None],97.5))] for k in ('same_sign_rate','abs_delta_p50_cm','abs_delta_p95_cm','pearson')}
if __name__=='__main__':main()
