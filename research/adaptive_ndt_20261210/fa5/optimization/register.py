"""Optimize the complete dynamic continuous geometry objective with SciPy L-BFGS-B."""
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import _pose, scale_and_bounds


class Registration:
    def __init__(self, field, source, seed_t, seed_R, arm):
        self.field=field
        self.source=np.asarray(source,float)
        self.seed_t=np.asarray(seed_t,float)
        self.seed_R=np.asarray(seed_R,float)
        self.arm=arm
        self.L,self.bounds=scale_and_bounds(self.source)
        self.evaluations=0
        self.path=[]
        self._cache=None

    def value_gradient(self,z):
        z=np.asarray(z,float)
        if self._cache is not None and np.array_equal(z,self._cache[0]):
            return self._cache[1],self._cache[2]
        x,J=_pose(self.source,self.seed_t,self.seed_R,z,self.L)
        q=self.field.query(x,self.arm)
        f=float(np.mean(q.cost))
        g=np.einsum('ni,nij->j',q.gradient,J)/len(self.source)
        self.evaluations+=1
        self._cache=(z.copy(),f,g.copy(),q)
        return f,g

    def solve(self,maxiter=60):
        start=time.perf_counter()
        initial_f,initial_g=self.value_gradient(np.zeros(6))
        def callback(z):
            f,g=self.value_gradient(z)
            q=self._cache[3]
            self.path.append({'iteration':len(self.path)+1,'z_scaled_m':np.asarray(z).tolist(),
                'cost':f,'gradient':g.tolist(),'gradient_inf':float(np.linalg.norm(g,np.inf)),
                'supported':int(q.supported.sum()),'plane_used':int(q.plane_used.sum()),
                'line_used':int(q.line_used.sum()),'point_used':int(q.point_used.sum()),
                'pair_count':q.pair_count,'query_ms':q.query_ms})
        ans=minimize(self.value_gradient,np.zeros(6),method='L-BFGS-B',jac=True,
                     bounds=self.bounds.tolist(),callback=callback,
                     options={'maxiter':maxiter,'maxls':20,'ftol':1e-10,'gtol':1e-5,'maxcor':12})
        z=np.asarray(ans.x,float);f,g=self.value_gradient(z);q=self._cache[3]
        at_bounds=bool(np.any(np.abs(z-self.bounds[:,0])<1e-5)|np.any(np.abs(z-self.bounds[:,1])<1e-5))
        pg=g.copy()
        pg[(z<=self.bounds[:,0]+1e-10)&(pg>0)]=0
        pg[(z>=self.bounds[:,1]-1e-10)&(pg<0)]=0
        pg_inf=float(np.linalg.norm(pg,np.inf))
        plateau=False
        if len(self.path)>=2:
            a,b=self.path[-2:]
            plateau=(np.linalg.norm(np.asarray(a['z_scaled_m'])-np.asarray(b['z_scaled_m']))<=1e-6
                     and abs(a['cost']-b['cost'])<=1e-9)
        converged=bool(ans.success and int(ans.nit)<maxiter and np.isfinite(f) and np.isfinite(g).all() and not at_bounds and
                       (pg_inf<=1e-4 or (ans.success and plateau)))
        status='qualified_gradient' if converged and pg_inf<=1e-4 else (
            'qualified_plateau' if converged else ('bound_hit' if at_bounds else str(ans.message)))
        R=Rotation.from_rotvec(z[3:]/self.L).as_matrix()@self.seed_R
        t=self.seed_t+z[:3]
        return {'status':status,'converged':converged,'scipy_success':bool(ans.success),
                'scipy_status':int(ans.status),'iterations':int(ans.nit),'evaluations':self.evaluations,
                'initial_cost':initial_f,'initial_gradient':initial_g.tolist(),'cost':f,
                'gradient':g.tolist(),'projected_gradient_inf':pg_inf,'at_bounds':at_bounds,
                'z_scaled_m':z.tolist(),'pose_xyz':t.tolist(),
                'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),
                'supported':int(q.supported.sum()),'plane_used':int(q.plane_used.sum()),
                'line_used':int(q.line_used.sum()),'point_used':int(q.point_used.sum()),
                'pair_count':q.pair_count,'last_query_ms':q.query_ms,
                'elapsed_ms':(time.perf_counter()-start)*1000.,'path':self.path}
