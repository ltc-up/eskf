#!/usr/bin/env python3
"""Finite-difference the *actual* FA4 H2 dynamic objective at its stall poses."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT / 'research/adaptive_ndt_20261210/fa1'),
                str(ROOT / 'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import H2Objective, _pose

FA3 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
FA2 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
FA4 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14')
OUT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/fa4_stall_gradient_audit.json')


def terms_cost(fr, z):
    obj = fr.parent
    x, _ = _pose(obj.source, obj.seed_t, obj.seed_R, z, obj.L)
    by = {'outlier': fr.outlier_sum / len(x), 'plane': 0., 'native': 0.}
    for i, _, weight, A, center, kind in fr.terms:
        r = np.atleast_2d(A) @ (x[i] - center)
        v = float(r @ r)
        if obj.robust == 'geman_mcclure':
            c = obj.gm_scale
            loss = .5 * c*c * v / (c*c + v)
        else:
            norm = v**.5
            loss = .5*v if norm <= 2 else 2*norm-2
        by[kind] += weight * loss / len(x)
    return by


def cosine(a, b):
    return float(a @ b / max(1e-15, np.linalg.norm(a)*np.linalg.norm(b)))


def main():
    source = json.loads((FA3/'results/candidate_alignments.json').read_text())
    ablation = json.loads((FA4/'results/h2_ablation.json').read_text())
    fit_index = {(e['dataset'], int(e['frame'])): e for e in ablation['events']}
    rows = []
    for e in source['events']:
        ds, frame = e['dataset'], int(e['frame'])
        fit = fit_index[(ds, frame)]['fits']['H2-D']
        if fit['status'] != 'outer_no_full_decrease':
            continue
        native = json.loads((FA2/f'native/native_{ds.lower()}_{frame}.json').read_text())
        points = pcd.read_pcd_xyz(e['source_path'])
        target = pcd.read_pcd_xyz(e['map_path'])
        components, _ = build_components(target)
        obj = H2Objective(native, components, points, np.asarray(e['seed_xyz']),
                          Rotation.from_quat(e['seed_qxyzw']).as_matrix(),
                          hard_support_guard=False, robust='geman_mcclure', gm_scale=2.)
        z = np.asarray(fit['z_scaled_m'], float)
        frozen = obj.freeze(z)
        value, frozen_g, _, before = frozen(z)
        eps = 2e-6
        full_g = np.zeros(6)
        plus_g = np.zeros(6)
        minus_g = np.zeros(6)
        smooth = []
        base_ids = obj.associations(_pose(obj.source,obj.seed_t,obj.seed_R,z,obj.L)[0])
        for k in range(6):
            d = np.eye(6)[k] * eps
            fp,_ = obj.full_cost(z+d)
            fm,_ = obj.full_cost(z-d)
            full_g[k] = (fp-fm)/(2*eps)
            plus_g[k] = (fp-value)/eps
            minus_g[k] = (value-fm)/eps
            ids_p = obj.associations(_pose(obj.source,obj.seed_t,obj.seed_R,z+d,obj.L)[0])
            ids_m = obj.associations(_pose(obj.source,obj.seed_t,obj.seed_R,z-d,obj.L)[0])
            smooth.append(bool(np.array_equal(ids_p,base_ids) and np.array_equal(ids_m,base_ids)))
        last = fit['history'][-1]
        proposal = np.asarray(last['inner']['z_scaled_m'],float)
        direction = proposal-z
        proposal_frozen = frozen(proposal)[0]
        proposal_full, after = obj.full_cost(proposal)
        xprop,_ = _pose(obj.source,obj.seed_t,obj.seed_R,proposal,obj.L)
        ids_prop = obj.associations(xprop)
        weights_before = sum(t[2] for t in frozen.terms)/len(points)
        weights_after = sum(t[2] for t in obj.freeze(proposal).terms)/len(points)
        row = {'dataset':ds,'frame':frame,'status':fit['status'],'pose_z_scaled_m':z.tolist(),
               'full_cost':float(value),'frozen_gradient':frozen_g.tolist(),
               'full_dynamic_gradient_fd':full_g.tolist(),
               'dynamic_minus_frozen_gradient':(full_g-frozen_g).tolist(),
               'frozen_gradient_norm':float(np.linalg.norm(frozen_g)),
               'full_gradient_norm':float(np.linalg.norm(full_g)),
               'gradient_cosine':cosine(frozen_g,full_g),
               'proposal_direction':direction.tolist(),
               'proposal_dot_full_gradient':float(direction@full_g),
               'proposal_dot_frozen_gradient':float(direction@frozen_g),
               'fd_same_direct7_membership_by_axis':smooth,
               'fd_plus_one_sided':plus_g.tolist(),'fd_minus_one_sided':minus_g.tolist(),
               'direct7_pair_identity_changes_at_full_proposal':int(np.count_nonzero(ids_prop!=base_ids)),
               'frozen_cost_at_proposal':float(proposal_frozen),
               'actual_dynamic_cost_at_proposal':float(proposal_full),
               'frozen_predicted_change':float(proposal_frozen-value),
               'actual_dynamic_change':float(proposal_full-value),
               'cost_terms_current':terms_cost(frozen,z),
               'cost_terms_dynamic_proposal':terms_cost(obj.freeze(proposal),proposal),
               'effective_weight_per_source_current':float(weights_before),
               'effective_weight_per_source_proposal':float(weights_after),
               'support_before':before,'support_after':after}
        rows.append(row)
        print(ds,frame,'cos',row['gradient_cosine'],'dot',row['proposal_dot_full_gradient'],flush=True)
    OUT.write_text(json.dumps({'method':'six FA4 H2-D final outer acceptance stalls; full dynamic cost FD at actual end poses; all scaled 6D coordinates','epsilon_scaled_m':2e-6,'rows':rows},indent=2,allow_nan=False)+'\n')
    print('wrote',OUT)


if __name__ == '__main__':
    main()
