#!/usr/bin/env python3
"""Compare cross-lap errors for NDT, nearest-header Seed, Prior, and ESKF."""
import csv, math, json
from pathlib import Path
import numpy as np
from scipy.stats import pearsonr, spearmanr

BASE=Path('/media/ltc/新加卷/autoeagle')
SRC=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/sim1_ndt_header_scored.csv'
OUT=BASE/'eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16'
LAP=2965.9041534156104
BIN=5.0

def read(p):
    with p.open(newline='') as s:return list(csv.DictReader(s))
def write(p,rows):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open('w',newline='') as s:
        w=csv.DictWriter(s,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def value(row,key):
    try:
        v=float(row[key]);return v if math.isfinite(v) else math.nan
    except (KeyError,ValueError,TypeError):return math.nan
def corr(a,b,kind):
    a=np.asarray(a,float);b=np.asarray(b,float);m=np.isfinite(a)&np.isfinite(b);a=a[m];b=b[m]
    if len(a)<3 or np.std(a)==0 or np.std(b)==0:return None
    return float((pearsonr(a,b).statistic if kind=='pearson' else spearmanr(a,b).statistic))
def stats(a,b):
    a=np.asarray(a,float);b=np.asarray(b,float);d=b-a
    return {'n_pairs':len(a),'same_sign_rate':float(np.mean(np.sign(a)==np.sign(b))),
      'pearson':corr(a,b,'pearson'),'spearman':corr(a,b,'spearman'),
      'abs_delta_p50':float(np.median(np.abs(d))),'abs_delta_p95':float(np.percentile(np.abs(d),95))}

def main():
    rows=read(SRC)
    axes={'lateral':('ndt_lateral_error_m','seed_lateral_error_m','prior_lateral_m','eskf_lateral_error_m'),
          'longitudinal':('ndt_longitudinal_error_m','seed_longitudinal_error_m','prior_longitudinal_m','eskf_longitudinal_error_m'),
          'yaw':('ndt_yaw_error_deg','seed_yaw_error_deg','prior_yaw_error_deg','eskf_yaw_error_deg')}
    names=('NDT','nearest_header_seed','exact_event_prior','same_header_eskf')
    records=[]
    for r in rows:
        if r['ndt_match_valid'].lower()!='true' or r['converged'].lower()!='true':continue
        arc=value(r,'arc_s_m'); lap=int(math.floor(arc/LAP)); phase=arc-lap*LAP
        rec={'lap':lap,'phase_bin_5m':int(phase//BIN),'phase_m':phase,'observation_id':r['observation_id'],'header_ns':r['header_ns'],
             'seed_is_exact_consumed':False,'prior_exact_event_join':r['prior_event_join'].lower()=='true',
             'eskf_same_header_available':r['eskf_same_header_available'].lower()=='true'}
        for ax,cols in axes.items():
            for name,col in zip(names,cols):rec[f'{name}_{ax}']=value(r,col)
        records.append(rec)
    # Collapse repeated frames to one robust visit estimate per physical 5m cell.
    cells={}
    for r in records:cells.setdefault((r['lap'],r['phase_bin_5m']),[]).append(r)
    visit=[]
    for (lap,b),rr in sorted(cells.items()):
        out={'lap':lap,'phase_bin_5m':b,'phase_center_m':(b+.5)*BIN,'frames':len(rr),
             'eskf_frames':sum(r['eskf_same_header_available'] for r in rr)}
        for ax in axes:
            for n in names:
                v=[r[f'{n}_{ax}'] for r in rr];v=[x for x in v if math.isfinite(x)]
                out[f'{n}_{ax}_median']=float(np.median(v)) if v else math.nan
        visit.append(out)
    write(OUT/'cross_lap_source_visits.csv',visit)
    paired=[]
    for i,a in enumerate(visit):
        for b in visit[i+1:]:
            if a['phase_bin_5m']!=b['phase_bin_5m'] or a['lap']==b['lap']:continue
            if a['lap']>b['lap']:a,b=b,a
            z={'lap_a':a['lap'],'lap_b':b['lap'],'phase_bin_5m':a['phase_bin_5m']}
            for ax in axes:
                for n in names:
                    x=a[f'{n}_{ax}_median'];y=b[f'{n}_{ax}_median']
                    z[f'{n}_{ax}_a']=x;z[f'{n}_{ax}_b']=y
            paired.append(z)
    write(OUT/'cross_lap_source_pairs.csv',paired)
    pair_summary=[]
    for n in names:
      for ax in axes:
        x=np.array([r[f'{n}_{ax}_a'] for r in paired]);y=np.array([r[f'{n}_{ax}_b'] for r in paired]);ok=np.isfinite(x)&np.isfinite(y)
        d=stats(x[ok],y[ok]) if ok.any() else {'n_pairs':0}
        pair_summary.append({'source':n,'axis':ax,**d,
           'semantic_note':{'nearest_header_seed':'nearest Header query, not exact consumed Seed','exact_event_prior':'same observation ID and Header raw-innovation reconstruction','same_header_eskf':'only rows marked same Header; not an ESKF observation ablation'}.get(n,'frozen NDT match')})
    write(OUT/'cross_lap_source_repeatability.csv',pair_summary)
    # Hold out one lap, predict errors from other laps in adjacent 25m cells.
    rows_pred=[];n25=int(math.ceil(LAP/25.0))
    for held in sorted({r['lap'] for r in visit}):
      train=[r for r in visit if r['lap']!=held];test=[r for r in visit if r['lap']==held]
      for n in names:
       for ax in axes:
        key=f'{n}_{ax}_median';bins={}
        for r in train:
            v=r[key]
            if math.isfinite(v):bins.setdefault(int(r['phase_center_m']//25),[]).append((r['lap'],v))
        yy=[];pp=[];sup=[]
        for r in test:
            b=int(r['phase_center_m']//25)%n25;vals=[];laps=set()
            for off in (-1,0,1):
                for lp,v in bins.get((b+off)%n25,[]):vals.append(v);laps.add(lp)
            good=len(laps)>=2 and bool(vals);y=r[key]
            if not math.isfinite(y):continue
            yy.append(y);pp.append(float(np.median(vals)) if good else 0.0);sup.append(good)
        if yy:
            e=np.asarray(yy)-np.asarray(pp)
            rows_pred.append({'source':n,'axis':ax,'held_lap':held,'n_cells':len(yy),'coverage':float(np.mean(sup)),
              'raw_B0_rmse':float(np.sqrt(np.mean(np.asarray(yy)**2))),'B2_space_rmse':float(np.sqrt(np.mean(e*e))),
              'B2_abs_p50':float(np.median(np.abs(e))),'B2_abs_p95':float(np.percentile(np.abs(e),95)),
              'semantic_note':'same-route GT-phase offline model; seed uses nearest Header lookup'})
    write(OUT/'cross_lap_source_loo.csv',rows_pred)
    summary={'visit_rows':len(visit),'pair_rows':len(paired),'loo_rows':len(rows_pred),
      'eskf_same_header_valid_rows':sum(r['eskf_same_header_available'] for r in records),
      'prior_exact_event_rows':sum(r['prior_exact_event_join'] for r in records),
      'seed_exact_consumer_rows':0,'source_names':names,
      'method':'5m per-lap/cell median pairs; 25m adjacent-bin median leave-one-lap; unsupported predictions use zero but remain included'}
    (OUT/'cross_lap_source_comparison.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
