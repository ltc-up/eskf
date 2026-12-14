import numpy as np
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import minimize, LMSettings

def test_trust_solver_requires_gradient_stationarity():
    def f(z):
        d=z.copy();d[0]-=.1
        return .5*float(d@d),d,np.eye(6),{'association_signature':'fixed'}
    b=np.array([[-1.,1.]]*6)
    r=minimize(f,b,settings=LMSettings(max_iterations=50))
    assert r['converged'] and r['status']=='gradient_tolerance'
    assert r['projected_gradient_inf']<=1e-5

def test_small_step_with_large_gradient_is_not_success():
    def f(z): return -float(z[0]),np.array([-1.,0,0,0,0,0]),np.eye(6),{'association_signature':'fixed'}
    b=np.array([[-1.,1.]]*6)
    r=minimize(f,b,settings=LMSettings(step_tol_m=.5))
    assert not r['converged']
    assert r['status']=='bound_or_step_stall'
