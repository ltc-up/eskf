#!/usr/bin/env python3
"""Structured synthetic qualification and a shareable geometry curve."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField,CAP_M2
from research.adaptive_ndt_20261210.fa5.tests.test_continuous_field import plane,native
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration

OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14')

def fd(field,x,arm):
    h=1e-6;v=[]
    for k in range(3):
        d=np.eye(3)[k]*h
        v.append((field.query((x+d)[None,:],arm).cost[0]-field.query((x-d)[None,:],arm).cost[0])/(2*h))
    g=field.query(x[None,:],arm).gradient[0]
    return float(np.linalg.norm(g-v)/max(1.,np.linalg.norm(v)))

def main():
    c=[plane((0.,0.,0.)),plane((.8,0.,0.)),plane((0.,.8,0.))]
    field=ContinuousGeometryField(c,native(c,offset=(.3,-.4,.2)))
    samples=[np.array([x,y,z]) for x in (.1,.2,.4) for y in (.1,.4) for z in (-.1,.0,.03,.2)]
    gradient_errors={arm:max(fd(field,x,arm) for x in samples) for arm in ('G0','G1','G2')}
    on=np.array([[x,.2,0.] for x in np.linspace(-.4,1.1,61)])
    plane_vals={arm:field.query(on,arm).cost.tolist() for arm in ('G0','G1','G2')}
    plane_grad={arm:field.query(on,arm).gradient.tolist() for arm in ('G0','G1','G2')}
    double=ContinuousGeometryField([plane((0,0,-.01)),plane((0,0,.01))])
    z=np.linspace(-.04,.04,321)
    curve=double.query(np.column_stack([np.zeros_like(z),np.zeros_like(z),z]),'G1').cost
    walls={'left_cost':float(double.query(np.array([[0,0,-.01]]),'G1').cost[0]),
           'middle_cost':float(double.query(np.array([[0,0,0.]]),'G1').cost[0]),
           'right_cost':float(double.query(np.array([[0,0,.01]]),'G1').cost[0])}
    rng=np.random.default_rng(17);pts=rng.uniform(-.4,.4,(35,3))
    sparse=ContinuousGeometryField([],map_points=pts)
    fit=Registration(sparse,pts,np.array([.02,-.03,.01]),np.eye(3),'G3').solve()
    out={'gradient_relative_error_max':gradient_errors,
         'coplanar_on_surface_max_cost':{k:max(v) for k,v in plane_vals.items()},
         'coplanar_on_surface_max_tangential_gradient':{k:float(np.max(np.abs(np.asarray(v)[:,:2]))) for k,v in plane_grad.items()},
         'parallel_two_layer':walls,'no_support_cost_m2':float(sparse.query(np.array([[20.,0.,0.]]),'G3').cost[0]),
         'known_rigid_point_recovery':{'status':fit['status'],'translation_norm_m':float(np.linalg.norm(fit['pose_xyz'])),
                                       'initial_cost':fit['initial_cost'],'final_cost':fit['cost']},
         'gate1_pass':bool(max(gradient_errors.values())<=1e-5 and
             max(max(v) for v in plane_vals.values())<1e-10 and
             walls['middle_cost']>walls['left_cost'] and walls['middle_cost']>walls['right_cost'] and
             abs(fit['cost'])<fit['initial_cost'])}
    (OUT/'results/synthetic_gate1.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    fig,ax=plt.subplots(figsize=(6,3.5))
    ax.plot(z*100,curve,label='separate surfaces, G1')
    ax.axvline(-1,color='gray',ls='--');ax.axvline(1,color='gray',ls='--')
    ax.set(xlabel='height relative to midpoint (cm)',ylabel='bounded squared proxy (m²)',title='Two 2 cm separated planes')
    ax.legend();fig.tight_layout();fig.savefig(OUT/'figures/two_layer_curve.png',dpi=150)
    print(json.dumps(out,indent=2))
if __name__=='__main__':main()
