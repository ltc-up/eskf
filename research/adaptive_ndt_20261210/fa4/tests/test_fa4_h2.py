import numpy as np
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import H2Objective

def tiny_obj(guard=True,robust='huber',outlier=2.):
    cell={'key':[0,0,0],'mean':[0.,0.,0.],
          'inverse_covariance_row_major':np.eye(3).reshape(-1).tolist()}
    export={'gauss_d2':1.,'gaussian_cells':[cell]}
    return H2Objective(export,[],np.array([[.1,0.,0.]]),np.zeros(3),np.eye(3),
                       resolution=1.5,hard_support_guard=guard,robust=robust,
                       gm_scale=2.,outlier_cost=outlier)

def test_old_guard_rejects_but_b_preserves_finite_outlier_cost():
    old=tiny_obj(True);fixed=tiny_obj(False)
    z=np.array([3.,0.,0.,0.,0.,0.])
    fa,ia=old.full_cost(z);fb,ib=fixed.full_cost(z)
    assert ia['seed_eligible_lost']==1 and np.isinf(fa)
    assert ib['seed_eligible_lost']==1 and np.isfinite(fb)
    assert np.isclose(fb,2.)

def test_geman_mcclure_cap_matches_no_support_atom():
    obj=tiny_obj(False,'geman_mcclure',outlier=2.)
    c=obj.gm_scale
    rho=lambda u:.5*c*c*u*u/(c*c+u*u)
    assert rho(1e6)<2. and np.isclose(rho(0.),0.)
    assert np.isclose(obj.outlier_cost,.5*c*c)

def test_default_constructor_keeps_fa3_guard_semantics():
    obj=tiny_obj()
    z=np.array([3.,0.,0.,0.,0.,0.])
    assert np.isinf(obj.full_cost(z)[0])

def test_geman_mcclure_frozen_gradient_matches_six_dof_finite_difference():
    obj=tiny_obj(False,'geman_mcclure',outlier=2.)
    frozen=obj.freeze(np.zeros(6))
    z=np.array([.07,-.02,.03,.002*obj.L,-.0015*obj.L,.001*obj.L])
    _,g,_,_=frozen(z);fd=np.zeros(6)
    for k in range(6):
        eps=1e-6 if k<3 else 1e-6*obj.L
        d=np.zeros(6);d[k]=eps
        fd[k]=(frozen(z+d)[0]-frozen(z-d)[0])/(2*eps)
    assert np.max(np.abs(g-fd))<1e-5
