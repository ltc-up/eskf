"""Independent exact linear-Gaussian check of passive stochastic cloning."""
import json
import numpy as np
from scipy.linalg import block_diag

def run():
    F=np.array([[1.,.1],[0.,1.]])
    Q=np.array([[2e-4,1e-4],[1e-4,3e-3]])
    H=np.array([[1.,0.]])
    R=np.array([[7e-3]])
    m0=np.array([.4,-.2]);P0=np.array([[.08,.012],[.012,.04]])
    N=5
    # Build exact joint Gaussian for [x0,x1,...,xN].
    means=[m0]; blocks=[[None]*(N+1) for _ in range(N+1)]
    blocks[0][0]=P0
    for k in range(1,N+1):
        means.append(F@means[-1]);
        for j in range(k):blocks[k][j]=F@blocks[k-1][j];blocks[j][k]=blocks[k][j].T
        blocks[k][k]=F@blocks[k-1][k-1]@F.T+Q
    mu=np.concatenate(means);P=np.block(blocks)
    ys=np.array([.39,.43,.45,.48,.51])
    HH=np.zeros((N,2*(N+1)));
    for k in range(1,N+1):HH[k-1,2*k]=1.
    RR=np.eye(N)*R[0,0];innov=ys-HH@mu;S=HH@P@HH.T+RR
    exact_mu=mu+P@HH.T@np.linalg.solve(S,innov)
    exact_P=P-P@HH.T@np.linalg.solve(S,HH@P)
    # Sequential current state + passive clone state, singular at initialization.
    x=m0.copy();c=m0.copy();Pc=P0.copy();X=P0.copy();Px=P0.copy()
    assert np.max(np.abs((Px+Pc-X-X.T)))<1e-15
    for k,y in enumerate(ys,1):
        x=F@x;Px=F@Px@F.T+Q;X=F@X
        S1=H@Px@H.T+R;K=Px@H.T@np.linalg.inv(S1);Kc=X.T@H.T@np.linalg.inv(S1);r=np.array([y])-H@x
        x=x+(K@r).ravel();c=c+(Kc@r).ravel()
        Px=(np.eye(2)-K@H)@Px@(np.eye(2)-K@H).T+K@R@K.T
        X=X-K@H@X
        Pc=Pc-Kc@S1@Kc.T
        # Compare current and cloned marginals and cross covariance against batch result.
        Hk=HH[:k];Rk=RR[:k,:k];Sk=Hk@P@Hk.T+Rk
        exact_mu=mu+P@Hk.T@np.linalg.solve(Sk,ys[:k]-Hk@mu)
        exact_P=P-P@Hk.T@np.linalg.solve(Sk,Hk@P)
        ei=2*k;errs=[np.max(abs(x-exact_mu[ei:ei+2])),np.max(abs(c-exact_mu[:2])),np.max(abs(Px-exact_P[ei:ei+2,ei:ei+2])),np.max(abs(Pc-exact_P[:2,:2])),np.max(abs(X-exact_P[ei:ei+2,:2]))]
        if max(errs)>2e-12:raise AssertionError((k,errs))
    dvar=Px+Pc-X-X.T
    return {'max_batch_mean_cov_error':float(max(errs)),'initial_relative_variance_max':0.0,'final_relative_covariance_eigenvalues':np.linalg.eigvalsh((dvar+dvar.T)/2).tolist(),'pass':True}
def geometry():
    from scipy.spatial.transform import Rotation as Rot
    from clone_diag import config,jrear,jr
    l=config('l44');R=Rot.from_euler('ZYX',[1.1,-.24,.31]).as_matrix();p=np.array([4.,-2.,.8]);eps=1e-6
    j=jrear(R,l);num=np.zeros((2,15))
    for i in range(15):
        d=np.eye(15)[i]*eps
        def h(z):return (p+z[:3]-R@Rot.from_rotvec(z[6:9]).as_matrix()@l)[:2]
        num[:,i]=(h(d)-h(-d))/(2*eps)
    v=np.array([.12,-.08,.06]);base=Rot.from_rotvec(v)
    reset=np.column_stack([((base.inv()*Rot.from_rotvec(v+eps*np.eye(3)[i])).as_rotvec()-(base.inv()*Rot.from_rotvec(v-eps*np.eye(3)[i])).as_rotvec())/(2*eps) for i in range(3)])
    a=float(np.max(abs(j-num)));b=float(np.max(abs(jr(v)-reset)))
    assert a<1e-8 and b<1e-8,(a,b)
    return dict(rear_jacobian_max_error=a,reset_jacobian_max_error=b,nonzero_lever_m=l.tolist(),pass_=True)
if __name__=='__main__':print(json.dumps(dict(linear=run(),geometry=geometry()),indent=2))
