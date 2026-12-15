#!/usr/bin/env python3
"""Structured bridge counterexample from the FA5 test geometry."""
import json
import numpy as np
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.tests.test_continuous_field import bridged_layers,group_plane

def main():
    comps=bridged_layers(); old=ContinuousGeometryField(comps,grouping='transitive')
    new=ContinuousGeometryField(comps,grouping='consistent')
    z=np.array([-.01,0.,.01]);x=np.column_stack((np.zeros(3),np.zeros(3),z))
    a=old.query(x,'G1');b=new.query(x,'G1')
    out={'classification':'SYNTHETIC_STRUCTURE_GROUPING_COUNTEREXAMPLE',
      'components':len(comps),'transitive_group_count':old.n_structures,'consistent_group_count':new.n_structures,
      'transitive_labels':old.structure.tolist(),'consistent_labels':new.structure.tolist(),
      'query_z_m':z.tolist(),'G1A_cost_m2':a.cost.tolist(),'G1B_cost_m2':b.cost.tolist(),
      'G1A_gradient_xyz':a.gradient.tolist(),'G1B_gradient_xyz':b.gradient.tolist(),
      'middle_lower_than_both_true_layers_G1A':bool(a.cost[1]<min(a.cost[0],a.cost[2])),
      'middle_lower_than_both_true_layers_G1B':bool(b.cost[1]<min(b.cost[0],b.cost[2])),
      'scope':'constructed geometry only; not an estimate of real-frame causal frequency'}
    rail=[group_plane(float(v),0.,0.,(0.,1.,0.)) for v in range(-5,6)]
    radius=80.
    bend=[group_plane(float(v),v*v/(2*radius),0.,(-v/radius,1.,0.)) for v in range(-5,6)]
    path=np.linspace(-3.5,3.5,71);curve=np.column_stack((path,path*path/(2*radius),np.zeros(len(path))))
    out['continuity_tradeoff']={}
    for name,items,query in [('straight_guardrail',rail,np.column_stack((path,np.zeros(len(path)),np.zeros(len(path))))),('slow_curve',bend,curve)]:
        fa=ContinuousGeometryField(items,grouping='transitive');fb=ContinuousGeometryField(items,grouping='consistent')
        qa=fa.query(query,'G1');qb=fb.query(query,'G1')
        out['continuity_tradeoff'][name]={'G1A_groups':fa.n_structures,'G1B_groups':fb.n_structures,
          'G1A_all_supported':bool(qa.supported.all()),'G1B_all_supported':bool(qb.supported.all()),
          'G1A_max_adjacent_cost_change_m2':float(np.max(np.abs(np.diff(qa.cost)))),
          'G1B_max_adjacent_cost_change_m2':float(np.max(np.abs(np.diff(qb.cost)))),
          'G1A_G1B_cost_abs_delta_max_m2':float(np.max(np.abs(qa.cost-qb.cost)))}
    print(json.dumps(out,indent=2,allow_nan=False))
if __name__=='__main__':main()
