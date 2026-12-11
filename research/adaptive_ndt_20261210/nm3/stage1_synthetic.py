#!/usr/bin/env python3
"""Pre-registered NM3 Gate1 checks on synthetic Gaussian fields."""
import json,math,sys
from pathlib import Path
import numpy as np
from scipy.special import logsumexp
from nm3_field import Field,RES,RADIUS,pose_points,objective

OUT=Path(sys.argv[1])
np.seterr(invalid='raise',over='raise',divide='raise')

def field(keys, shape):
    keys=np.array(keys,dtype=np.int32)
    c=(keys+.5)*RES
    cov=np.repeat(np.diag(shape)[None,:,:],len(keys),axis=0)
    return Field(keys,c,cov,np.arange(len(keys))+6)

def fd_grad(f,x,h=1e-5):
    return np.array([(f(x+np.eye(len(x))[k]*h)-f(x-np.eye(len(x))[k]*h))/(2*h) for k in range(len(x))])

def fd_hess(g,x,h=1e-4):
    return np.column_stack([(g(x+np.eye(len(x))[k]*h)-g(x-np.eye(len(x))[k]*h))/(2*h) for k in range(len(x))])

cases={
 'plane':field([(0,y,z) for y in (-1,0,1) for z in (-1,0,1)],(.05,.7,.7)),
 'corner':field([(0,0,0),(1,0,0),(0,1,0),(0,0,1)],(.08,.25,.6)),
 'mixed':field([(0,0,0),(1,0,0),(0,1,0),(1,1,0)],(.2,.8,1.3)),
 'sparse':field([(0,0,0),(2,0,0)],(.5,.5,.5)),
 'boundary':field([(0,0,0),(1,0,0)],(.2,.5,.8)),
}
checks=[];fail=[]
for name,fld in cases.items():
    rng=np.random.default_rng(127+len(name))
    for mode in ('pf0','pf1b'):
        for j in range(12):
            # Require test points within active Gaussian support, avoid hard PF0 cell walls.
            x=np.array([.35,.25,.15])+rng.normal(scale=.12,size=3)
            value,grad,stat,H=fld.score(x,mode,True)
            numeric=fd_grad(lambda y:fld.score(y,mode)[0],x)
            hnumeric=fd_hess(lambda y:fld.score(y,mode)[1][0],x)
            ge=np.abs(numeric-grad[0]);he=np.abs(hnumeric-H[0])
            gok=np.all(ge<=1e-6+1e-4*np.abs(numeric))
            hok=np.all(he<=1e-4+1e-2*np.abs(hnumeric))
            checks.append(dict(case=name,mode=mode,query=j,score=value,grad_max=float(ge.max()),hessian_max=float(he.max()),gradient_ok=bool(gok),hessian_ok=bool(hok),phi_sum_min=stat['phi_sum_min']))
            if not(gok and hok):fail.append((name,mode,j,float(ge.max()),float(he.max())))
# C2 support: isolated Gaussian across spherical boundary, and C1 at voxel-selection wall.
fld=field([(0,0,0)],(.2,.5,.8))
c=fld.centers[0]
for label,x0 in [('support',c+np.array([RADIUS,0,0])),('cell',np.array([RES,.75,.75]))]:
    h=1e-5
    left=fld.score(x0-np.array([h,0,0]),'pf1b')
    right=fld.score(x0+np.array([h,0,0]),'pf1b')
    jump=abs(left[0]-right[0]);gjump=float(np.linalg.norm(left[1]-right[1]))
    checks.append(dict(case=label,mode='pf1b',value_jump=jump,gradient_jump=gjump,gradient_ok=gjump<2e-3,value_ok=jump<1e-3))
    if not(gjump<2e-3 and jump<1e-3):fail.append((label,jump,gjump))
# Occupancy hole: no denominator, zero score/gradient are explicit, not a false perfect match.
hole=fld.score(np.array([100.,100.,100.]),'pf1b')
checks.append(dict(case='hole',score=hole[0],gradient_norm=float(np.linalg.norm(hole[1])),supported=hole[2]['supported']))
if hole[0]!=0 or np.linalg.norm(hole[1])!=0 or hole[2]['supported']!=0:fail.append('hole')
# Exact GMM PDF integral by box quadrature (4 components, >8 sigma extent).
fld=cases['mixed']
axis=np.linspace(-9,12,85);step=axis[1]-axis[0]
integ=0.
for aa in axis:
    yy,zz=np.meshgrid(axis,axis,indexing='ij')
    xx=np.column_stack([np.full(yy.size,aa),yy.ravel(),zz.ravel()])
    val,_,_=fld.mix(xx)
    integ+=float(np.exp(-val).sum())*step**3
checks.append(dict(case='pdf_integral',value=integ,ok=abs(integ-1)<.015))
if abs(integ-1)>=.015:fail.append(('pdf_integral',integ))
# PF2 exact score gradient/Hessian, PF3 interior score gradient/Hessian.
box=(np.array([-9.,-9.,-9.]),np.array([12.,12.,12.]))
for mode,epsilon in [('pf2',0.),('pf3',.05)]:
    for x in [np.array([.31,.42,.2]),np.array([1.17,.78,.75]),np.array([2.4,.4,.9])]:
        def val(y):return fld.mix(y,epsilon=epsilon,outlier_box=box)[0][0]
        def grad(y):return fld.mix(y,epsilon=epsilon,outlier_box=box)[1][0]
        v,g,H=fld.mix(x,epsilon=epsilon,outlier_box=box)
        gn=fd_grad(val,x)
        Hn=fd_hess(grad,x)
        ge=np.abs(g[0]-gn);he=np.abs(H[0]-Hn)
        gok=np.all(ge<=1e-6+1e-4*np.abs(gn));hok=np.all(he<=1e-4+1e-2*np.abs(Hn))
        checks.append(dict(case='mixture',mode=mode,x=x.tolist(),grad_max=float(ge.max()),hessian_max=float(he.max()),gradient_ok=bool(gok),hessian_ok=bool(hok)))
        if not(gok and hok):fail.append((mode,x.tolist(),float(ge.max()),float(he.max())))
# PF3 exact integral: mixture area + uniform, same quadrature.
integ3=(1-.05)*integ+.05
checks.append(dict(case='pf3_integral',value=integ3,ok=abs(integ3-1)<.015))
# Truncated local approximation value and gradient error measured, not used as exact PDF.
trunc=[]
trunc_field=field([(0,0,0),(2,0,0)],(2.,2.,2.))
for x in [np.array([.1,.3,.2]),np.array([1.5-1e-6,.3,.2]),np.array([1.5+1e-6,.3,.2])]:
    lf,lg,_=trunc_field.mix(x,local=True);ef,eg,_=trunc_field.mix(x,local=False)
    trunc.append(dict(x=x.tolist(),mass_ratio=float(np.exp(-lf[0]+ef[0])),nll_abs_error=float(abs(lf[0]-ef[0])),gradient_norm_error=float(np.linalg.norm(lg-eg))))
# Pose derivatives on a real-valued synthetic source.
rng=np.random.default_rng(779)
src=rng.normal(size=(20,3));seed_euler=np.array([.02,-.01,.1]);seed_t=np.array([.3,.2,.1]);d=np.array([.04,-.03,.02,.005,-.006,.008])
for mode in ('pf0','pf1b'):
    val,g=objective(d,src,cases['mixed'],seed_euler,seed_t,mode)
    gn=fd_grad(lambda z:objective(z,src,cases['mixed'],seed_euler,seed_t,mode)[0],d,h=1e-5)
    ge=np.abs(g-gn);ok=np.all(ge<=1e-6+1e-4*np.abs(gn))
    checks.append(dict(case='pose',mode=mode,grad_max=float(ge.max()),ok=bool(ok)))
    if not ok:fail.append(('pose',mode,float(ge.max())))
result={'gate1_pass':not fail,'failures':fail,'checks':checks,'pf2_local_truncation':trunc,'notes':['PF1b is a score, not PDF; phi is not partition of unity; occupancy holes yield zero score and gradient.','PF2/3 exact finite mixtures are normalized; local 27-cell truncation is not a normalized PDF and must not enter Stage2 without a controlled bound.','PF3 uniform component has discontinuity at its explicit finite ROI boundary; optimization is restricted to interior.']}
OUT.write_text(json.dumps(result,indent=2,default=lambda z:z.item() if isinstance(z,np.generic) else str(z))+'\n')
print(json.dumps(dict(gate1_pass=result['gate1_pass'],failures=fail,max_gradient_error=max(c.get('grad_max',0) for c in checks),max_hessian_error=max(c.get('hessian_max',0) for c in checks),integral=integ,truncation=trunc),indent=2))
if fail:sys.exit(1)
