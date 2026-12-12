"""Six-DoF L-BFGS alignment for bounded Gaussian-patch squared distance."""
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

def skew(v):
 x,y,z=v
 return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
def left_jacobian(w):
 a=np.linalg.norm(w);W=skew(w)
 if a<1e-7:return np.eye(3)+.5*W+(W@W)/6.
 return np.eye(3)+(1-np.cos(a))/a**2*W+(a-np.sin(a))/a**3*(W@W)
def objective_gradient(x,source,seed_p,seed_R,field,huber_scale=None):
 w=x[3:];Q=Rotation.from_rotvec(w).as_matrix();R=Q@seed_R;p=seed_p+x[:3]
 y=source@R.T+p;E,g,D=field.query_energy_gradient(y)
 if huber_scale is None:
  loss=E;g_eff=g
 else:
  delta=float(huber_scale)
  weight=np.minimum(1.,delta/np.maximum(D,1e-12))
  loss=np.where(D<=delta,E,delta*(D-.5*delta))
  g_eff=weight[:,None]*g
 gt=g_eff.mean(axis=0)
 rotated=source@R.T
 # For R=Exp(w)R0, dy/dw = -[R source]x J_l(w).
 Jr=left_jacobian(w)
 Jrot=-np.einsum('nij,jk->nik',np.array([skew(v) for v in rotated]),Jr)
 gr=np.einsum('ni,nij->j',g_eff,Jrot)/len(source)
 return float(np.mean(loss)),np.r_[gt,gr]
def align(source,seed_p,seed_R,field,maxiter=60,huber_scale=None):
 source=np.asarray(source,dtype=float);seed_p=np.asarray(seed_p,dtype=float)
 result=minimize(objective_gradient,np.zeros(6),args=(source,seed_p,seed_R,field,huber_scale),method='L-BFGS-B',jac=True,
  bounds=[(-1.5,1.5)]*3+[(-.08,.08)]*3,options={'maxiter':maxiter,'ftol':1e-9,'gtol':1e-5,'maxls':20,'maxcor':10})
 w=result.x[3:];R=Rotation.from_rotvec(w).as_matrix()@seed_R;p=seed_p+result.x[:3]
 return {'success':bool(result.success),'status':int(result.status),'message':str(result.message),'iterations':int(result.nit),
         'calls':int(result.nfev),'cost_m2':float(result.fun),'huber_scale_m':huber_scale,'pose_xyz':p.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),
         'delta_xyz_m':result.x[:3].tolist(),'delta_rotvec_rad':w.tolist(),'final_gradient_norm':float(np.linalg.norm(result.jac))}

def align_scaled(source,seed_p,seed_R,field,maxiter=60,huber_scale=None):
    """L-BFGS-B with rotation coordinates scaled by source RMS lever arm in metres."""
    source=np.asarray(source,dtype=float);radius=float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1))))
    radius=max(radius,1e-6)
    def fun(z):
        x=np.r_[z[:3],z[3:]/radius]
        f,g=objective_gradient(x,source,seed_p,seed_R,field,huber_scale)
        return f,np.r_[g[:3],g[3:]/radius]
    bounds=[(-1.5,1.5)]*3+[(-.08*radius,.08*radius)]*3
    result=minimize(fun,np.zeros(6),method='L-BFGS-B',jac=True,bounds=bounds,
       options={'maxiter':maxiter,'ftol':1e-9,'gtol':1e-5,'maxls':20,'maxcor':10})
    x=np.r_[result.x[:3],result.x[3:]/radius];R=Rotation.from_rotvec(x[3:]).as_matrix()@seed_R;p=seed_p+x[:3]
    return {'success':bool(result.success),'status':int(result.status),'message':str(result.message),'iterations':int(result.nit),
       'calls':int(result.nfev),'cost_m2':float(result.fun),'pose_xyz':p.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),
       'delta_xyz_m':x[:3].tolist(),'delta_rotvec_rad':x[3:].tolist(),'source_rms_radius_m':radius,
       'final_gradient_norm_scaled':float(np.linalg.norm(result.jac))}

def align_gn_lm(source,seed_p,seed_R,field,maxiter=60,huber_scale=None):
    """Damped point-distance GN with a strict actual-cost-decrease check."""
    source=np.asarray(source,dtype=float);x=np.zeros(6);lam=1e-3;accepted=0;reason='iteration_limit';cost=float('inf')
    radius=max(float(np.sqrt(np.mean(np.sum((source-source.mean(0))**2,axis=1)))),1e-6)
    for it in range(maxiter):
        w=x[3:];Q=Rotation.from_rotvec(w).as_matrix();R=Q@seed_R;p=seed_p+x[:3];rot=source@R.T;y=rot+p
        _,gE,D=field.query_energy_gradient(y)
        if huber_scale is None:
            loss=.5*D*D;weight=np.ones_like(D)
        else:
            delta=float(huber_scale);loss=np.where(D<=delta,.5*D*D,delta*(D-.5*delta));weight=np.minimum(1.,delta/np.maximum(D,1e-12))
        current=float(np.mean(loss));gD=np.divide(gE,D[:,None],out=np.zeros_like(gE),where=D[:,None]>1e-12)
        if huber_scale is not None:gD*=weight[:,None]
        Jrot=-np.einsum('nij,jk->nik',np.array([skew(v) for v in rot]),left_jacobian(w))
        Jall=np.concatenate([gD,np.einsum('ni,nij->nj',gD,Jrot)],axis=1)
        # Jall has translation xyz then rotation xyz. Apply the IRLS weight to both
        # residual and Jacobian so H and b correspond to the same robust objective.
        Jw=np.sqrt(weight)[:,None]*Jall;rw=np.sqrt(weight)*D
        H=np.einsum('ni,nj->ij',Jw,Jw)/len(source);b=np.einsum('ni,n->i',Jw,rw)/len(source)
        grad=np.mean(gE*weight[:,None],axis=0)
        if np.linalg.norm(np.r_[grad[:3],grad[3:]/radius])<1e-6:
            cost=current;reason='gradient_tolerance';break
        diag=np.maximum(np.diag(H),max(float(np.max(np.diag(H))),1e-12)*1e-8)
        try:step=np.linalg.solve(H+lam*np.diag(diag),-b)
        except np.linalg.LinAlgError:reason='singular_normal_matrix';break
        if not np.all(np.isfinite(step)):reason='nonfinite_step';break
        metric=np.linalg.norm(np.r_[step[:3],radius*step[3:]])
        if metric<1e-6:cost=current;reason='step_tolerance';break
        scale=1.;accepted_step=False
        for _ in range(12):
            trial=x+scale*step
            if np.any(np.abs(trial[:3])>1.5) or np.any(np.abs(trial[3:])>.08):
                scale*=.5;continue
            _,_,dtrial=field.query_energy_gradient(source@(Rotation.from_rotvec(trial[3:]).as_matrix()@seed_R).T+seed_p+trial[:3])
            if huber_scale is None:new=float(np.mean(.5*dtrial*dtrial))
            else:
                de=float(huber_scale);new=float(np.mean(np.where(dtrial<=de,.5*dtrial*dtrial,de*(dtrial-.5*de))))
            if new<current:
                x=trial;cost=new;accepted+=1;lam=max(lam/3.,1e-12);accepted_step=True;break
            scale*=.5
        if not accepted_step:
            lam*=10.
            if lam>1e12:reason='no_decreasing_step';cost=current;break
        elif abs(current-cost)<1e-10 and metric*scale<1e-5:
            reason='cost_and_step_tolerance';break
    else:it=maxiter-1
    R=Rotation.from_rotvec(x[3:]).as_matrix()@seed_R;p=seed_p+x[:3]
    return {'success':reason in ('gradient_tolerance','step_tolerance','cost_and_step_tolerance'),'status':reason,'iterations':it+1,
      'accepted_steps':accepted,'cost_m2':cost,'pose_xyz':p.tolist(),'pose_qxyzw':Rotation.from_matrix(R).as_quat().tolist(),
      'delta_xyz_m':x[:3].tolist(),'delta_rotvec_rad':x[3:].tolist(),'final_gradient_norm_scaled':float(np.linalg.norm(np.r_[grad[:3],grad[3:]/radius])) if 'grad' in locals() else None,
      'damping_final':lam,'huber_scale_m':huber_scale}
