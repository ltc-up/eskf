#!/usr/bin/env python3
"""Seven-frame local direction diagnostics; deliberately no pose covariance."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose,scale_and_bounds
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField

FA5=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results')
FA2=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/native')

def describe(H,R):
    H=.5*(H+H.T)
    eig=np.linalg.eigvalsh(H)
    lateral=np.r_[R[:,1],0.,0.,0.]
    fixed=float(lateral@H@lateral)
    try:
        inv=np.linalg.pinv(H,hermitian=True,rcond=1e-10)
        relaxed=float(1./(lateral@inv@lateral)) if np.min(eig)>1e-10 else None
    except np.linalg.LinAlgError:relaxed=None
    return {'scaled_eigenvalues':eig.tolist(),'lateral_fixed_other_dimensions':fixed,
            'lateral_relaxed_all_dimensions_schur_equivalent':relaxed,
            'scaled_rank_positive_1e_minus_10':int(np.count_nonzero(eig>1e-10))}

def main():
    archived=json.loads((FA5/'candidate_alignments.json').read_text())
    out=[]
    for e in archived['events']:
        ds,frame=e['dataset'],int(e['frame'])
        native=json.loads((FA2/f'native_{ds.lower()}_{frame}.json').read_text())
        source=pcd.read_pcd_xyz(e['source_path'])
        target=pcd.read_pcd_xyz(e['map_path'])
        components,_=build_components(target)
        field=ContinuousGeometryField(components,native)
        L,_=scale_and_bounds(source)
        nr=Rotation.from_quat(e['N0']['pose']['qxyzw']).as_matrix()
        native_H=-np.asarray(native['support']['hessian_native_coordinates_row_major'],float).reshape(6,6)/len(source)
        scale=np.diag([1.,1.,1.,1./L,1./L,1./L])
        ndt=describe(scale@native_H@scale,nr)
        methods={}
        for arm in ('G1','G2'):
            fit=e['fits'][arm]
            seed_t=np.asarray(native['seed_pose']['xyz']);seed_R=Rotation.from_quat(native['seed_pose']['qxyzw']).as_matrix()
            z=np.asarray(fit['z_scaled_m']);x,P=_pose(source,seed_t,seed_R,z,L)
            q=field.query(x,arm)
            # Empirical outer product of per-source cost gradients, not an NDT Hessian.
            Ji=np.einsum('ni,nij->nj',q.gradient,P)
            H=Ji.T@Ji/len(Ji)
            R=Rotation.from_quat(fit['pose_qxyzw']).as_matrix()
            methods[arm]={'gradient_outer_product':describe(H,R),'supported':int(q.supported.sum()),
                          'plane_used':int(q.plane_used.sum()),'query_ms':q.query_ms,
                          'gt_lateral_abs_m':abs(fit['gt_error']['lateral_m']),
                          'gt_xy_m':fit['gt_error']['xy_m']}
        out.append({'dataset':ds,'frame':frame,'native_fitness':e['N0']['fitness'],
                    'native_score_per_source':e['N0']['score']/len(source),
                    'native_supported_fraction':native['support']['coverage_fraction'],
                    'native_negative_score_Hessian':ndt,
                    'native_gt_lateral_abs_m':abs(e['N0']['gt_error']['lateral_m']),
                    'native_gt_xy_m':e['N0']['gt_error']['xy_m'],
                    'geometry':methods})
    path=FA5/'direction_information.json'
    path.write_text(json.dumps({'classification':'UNCALIBRATED_LOCAL_DIRECTION_PROXY',
      'scale':'translation m; rotation multiplied by inverse source RMS lever arm; raw objective magnitudes are not comparable',
      'native':'negative score Hessian at native endpoint, / source count',
      'geometry':'outer product of complete per-point cost gradients at candidate endpoint; not an exact Hessian or covariance',
      'rows':out},indent=2,allow_nan=False)+'\n')
    print('wrote',path)
if __name__=='__main__':main()
