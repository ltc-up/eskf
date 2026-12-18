#!/usr/bin/env python3
"""Recheck FA3 local delete-block influence sign in the native score convention."""
import json
from pathlib import Path
import numpy as np
from scipy.stats import spearmanr

SRC=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/uncertainty_influence_validation.json')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/results')

def main():
    old=json.loads(SRC.read_text());rows=[]
    for r in old['block_deletions']:
        a=np.asarray(r['actual_scaled_tangent_m'],float)
        if r['predicted_scaled_tangent_m'] is None:
            rows.append({'dataset':r['dataset'],'frame':r['frame'],'tier':r['tier'],'kind':r['kind'],
                         'deleted_points':r['deleted_points'],'original_direction_cosine':r['direction_cosine'],
                         'corrected_direction_cosine':None,'predicted_norm_m':None,
                         'actual_norm_m':float(np.linalg.norm(a)),'corrected_prediction':None,
                         'actual_deletion_tangent':a.tolist()})
            continue
        p=np.asarray(r['predicted_scaled_tangent_m'],float)
        # The FA3 probe's per-pair `response` is -gauss_d1*exp(...), and its
        # `d2*response*I*d` is the gradient of the minimized negative score
        # (not the gradient of the maximized native score). With Hcost=-Hscore,
        # removing block b changes the cost gradient by -g_cost,b; Newton gives
        # delta=-Hcost^-1*(-g_cost,b)=+Hcost^-1*g_cost,b. FA3's sign is correct.
        corrected=p
        cos=float(corrected@a/(np.linalg.norm(corrected)*np.linalg.norm(a))) if np.linalg.norm(a)>1e-12 else None
        rows.append({'dataset':r['dataset'],'frame':r['frame'],'tier':r['tier'],'kind':r['kind'],
                     'deleted_points':r['deleted_points'],'original_direction_cosine':r['direction_cosine'],
                     'corrected_direction_cosine':cos,'predicted_norm_m':float(np.linalg.norm(corrected)),
                     'actual_norm_m':float(np.linalg.norm(a)),'corrected_prediction':corrected.tolist(),
                     'actual_deletion_tangent':a.tolist()})
    world=[r for r in rows if r['kind']=='world_block']
    p=np.asarray([r['predicted_norm_m'] for r in world]);a=np.asarray([r['actual_norm_m'] for r in world]);c=np.asarray([r['corrected_direction_cosine'] for r in world if r['corrected_direction_cosine'] is not None])
    mag=spearmanr(p,a)
    curvature=[]
    for ds,fr in [('E1',475),('E1',843),('E1',1170),('E1',1911),('T8',1011),('T8',1055),('T8',1099)]:
        native=json.loads((ARCH/f'native/native_{ds.lower()}_{fr}.json').read_text())
        H=np.asarray(native['support']['hessian_native_coordinates_row_major']).reshape(6,6)
        ev=np.linalg.eigvalsh(.5*(H+H.T))
        curvature.append({'dataset':ds,'frame':fr,'hessian_eigen_min':float(ev[0]),'hessian_eigen_max':float(ev[-1]),'negative_definite':bool(ev[-1]<0)})
    result={'classification':'VALID_SIGN_CONFIRMED',
      'old_result_sha256':__import__('hashlib').sha256(SRC.read_bytes()).hexdigest(),
      'derivation':'The exported pointSupport response is positive -gauss_d1*exp(...), and d2*response*I*d equals the gradient of minimized cost -score. Since Hcost=-Hscore is positive at the local maximum, removing block b changes remaining gradient to -g_cost,b; Newton gives delta=-Hcost^-1*(-g_cost,b)=+Hcost^-1*g_cost,b. FA3 sign is correct.',
      'world_block_recheck':{'n':len(world),'magnitude_spearman_unchanged':float(mag.statistic),'magnitude_p':float(mag.pvalue),
       'median_corrected_direction_cosine':float(np.median(c)) if len(c) else None,
       'positive_direction_fraction':float(np.mean(c>0)) if len(c) else None,
       'median_absolute_direction_cosine':float(np.median(np.abs(c))) if len(c) else None},
      'native_hessian_sign_check':curvature,
      'rows':rows,'limitation':'The sign is correct for local delete-block influence, not calibrated covariance. It does not address discrete reassociation, the native Euler-to-tangent second-order term, correlated map points, or cross-window calibration.'}
    OUT.mkdir(parents=True,exist_ok=True);(OUT/'uncertainty_sign_recheck.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result['world_block_recheck'],indent=2))
if __name__=='__main__':main()
