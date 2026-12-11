#!/usr/bin/env python3
"""NM3 analytical NDT score fields. Research only, never imported by production."""
from __future__ import annotations
import math
import numpy as np
from scipy.spatial.transform import Rotation

RES = 1.5
OUTLIER = .55
C1 = 10.0 * (1.0 - OUTLIER)
C2 = OUTLIER / RES ** 3
D3 = -math.log(C2)
D1 = -math.log(C1 + C2) - D3
D2 = -2.0 * math.log((-math.log(C1 * math.exp(-.5) + C2) - D3) / D1)
AMP = -D1
RADIUS = 1.5 * RES
OFF7 = np.array([[0,0,0],[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]], dtype=np.int32)
OFF27 = np.array([(a,b,c) for a in (-1,0,1) for b in (-1,0,1) for c in (-1,0,1)],dtype=np.int32)

class Field:
    def __init__(self, keys, mean, cov, counts):
        self.keys=np.asarray(keys,dtype=np.int32)
        self.mean=np.asarray(mean,dtype=np.float64)
        self.cov=np.asarray(cov,dtype=np.float64)
        self.counts=np.asarray(counts,dtype=np.float64)
        if len(self.keys)!=len(self.mean) or len(self.keys)!=len(self.cov):raise ValueError('Gaussian shape')
        if np.any(np.linalg.eigvalsh(self.cov)<=0):raise ValueError('non-SPD Gaussian')
        self.inv=np.linalg.inv(self.cov)
        self.logdet=np.linalg.slogdet(self.cov)[1]
        self.key_to_index={tuple(k):i for i,k in enumerate(self.keys)}
        if len(self.key_to_index)!=len(self.keys):raise ValueError('duplicate voxel key')
        self.centers=(self.keys.astype(np.float64)+.5)*RES
        self.logpi=np.log(self.counts)-math.log(float(np.sum(self.counts)))

    def neighbors(self,x,wide):
        x=np.atleast_2d(np.asarray(x,dtype=np.float64)); offsets=OFF27 if wide else OFF7
        base=np.floor(x/RES).astype(np.int32)
        inds=np.full((len(x),len(offsets)),-1,dtype=np.int32)
        for j,off in enumerate(offsets):
            query=base+off
            inds[:,j]=[self.key_to_index.get(tuple(k),-1) for k in query]
        return inds

    def score(self,x,mode='pf1b',spatial_hessian=False):
        x=np.atleast_2d(np.asarray(x,dtype=np.float64))
        wide=mode!='pf0'
        inds=self.neighbors(x,wide)
        valid=inds>=0
        ix=np.maximum(inds,0)
        d=x[:,None,:]-self.mean[ix]
        b=np.einsum('nkjl,nkl->nkj',self.inv[ix],d,optimize=True)
        q=np.einsum('nkj,nkj->nk',d,b,optimize=True)
        s=AMP*np.exp(-.5*D2*q)*valid
        gs=-D2*s[:,:,None]*b
        if mode=='pf1b':
            v=x[:,None,:]-self.centers[ix]
            norm=np.linalg.norm(v,axis=2)
            u=norm/RADIUS
            inside=(u<1)&valid
            m=np.where(inside,np.maximum(1-u,0),0)
            phi=m**4*(4*u+1)
            gp=(-20/RADIUS**2)*m[:,:,None]**3*v
            f=s*phi
            g=gs*phi[:,:,None]+s[:,:,None]*gp
            if spatial_hessian:
                eye=np.eye(3)
                hs=s[:,:,None,None]*(D2**2*b[:,:,:,None]*b[:,:,None,:]-D2*self.inv[ix])
                hp=(-20/RADIUS**2)*(m[:,:,None,None]**3*eye-3*m[:,:,None,None]**2*np.einsum('nki,nkj->nkij',v,v,optimize=True)/(RADIUS*np.maximum(norm,1e-100))[:,:,None,None])
                h=phi[:,:,None,None]*hs+s[:,:,None,None]*hp+np.einsum('nki,nkj->nkij',gp,gs,optimize=True)+np.einsum('nki,nkj->nkij',gs,gp,optimize=True)
        else:
            f=s;g=gs
            if spatial_hessian:h=s[:,:,None,None]*(D2**2*b[:,:,:,None]*b[:,:,None,:]-D2*self.inv[ix])
        if not np.all(np.isfinite(f)) or not np.all(np.isfinite(g)):raise FloatingPointError('nonfinite score')
        val=float(np.sum(f))
        grad=np.sum(g,axis=1)
        result=(val,grad,dict(pairs=int(valid.sum()),positive_pairs=int((f>0).sum()),covered=int(np.any(valid,axis=1).sum()),supported=int(np.any(f>0,axis=1).sum()),phi_sum_min=float(np.min(np.sum(phi,axis=1))) if mode=='pf1b' else None))
        if spatial_hessian:return *result,np.sum(h,axis=1)
        return result

    def mix(self,x,local=False,epsilon=0.0,outlier_box=None):
        """Exact finite GMM unless local=True; local is explicitly non-normalized."""
        from scipy.special import logsumexp
        x=np.atleast_2d(np.asarray(x,dtype=np.float64))
        if local:
            ix=self.neighbors(x,True);valid=ix>=0;ix=np.maximum(ix,0)
        else:
            ix=np.broadcast_to(np.arange(len(self.mean),dtype=np.int32),(len(x),len(self.mean)))
            valid=np.ones(ix.shape,dtype=bool)
        d=x[:,None,:]-self.mean[ix]
        b=np.einsum('nkjl,nkl->nkj',self.inv[ix],d,optimize=True)
        q=np.einsum('nkj,nkj->nk',d,b,optimize=True)
        logs=self.logpi[ix]-1.5*math.log(2*math.pi)-.5*self.logdet[ix]-.5*q
        logs=np.where(valid,logs,-np.inf)
        logp=logsumexp(logs,axis=1)
        # Local truncation can have no supported Gaussian. Represent p=0 as +inf NLL
        # with zero derivative, rather than allowing (-inf)-(-inf) to create NaNs.
        supported=np.isfinite(logp)
        resp=np.zeros_like(logs)
        resp[supported]=np.exp(logs[supported]-logp[supported,None])
        gm=np.einsum('nk,nkj->nj',resp,b,optimize=True)
        hx=np.einsum('nk,nkjl->njl',resp,self.inv[ix],optimize=True)-np.einsum('nk,nkj,nkl->njl',resp,b,b,optimize=True)+np.einsum('ni,nj->nij',gm,gm,optimize=True)
        if epsilon:
            lo,hi=outlier_box
            vol=float(np.prod(hi-lo))
            inside=np.all((x>=lo)&(x<=hi),axis=1)
            # Outside is kept for mathematical PDF audit but is excluded from real optimization.
            lout=np.where(inside,math.log(epsilon)-math.log(vol),-np.inf)
            lp=np.logaddexp(math.log1p(-epsilon)+logp,lout)
            gamma=np.exp(math.log1p(-epsilon)+logp-lp)
            gamma=np.where(np.isfinite(gamma),gamma,0.0)
            h=gamma[:,None,None]*hx-gamma[:,None,None]*(1-gamma)[:,None,None]*np.einsum('ni,nj->nij',gm,gm,optimize=True)
            return -lp,gamma[:,None]*gm,h
        return -logp,gm,hx

def pose_points(source,seed_euler,seed_t,delta):
    """Pose and exact Euler derivatives as frozen in plan.md."""
    roll,pitch,yaw=np.asarray(seed_euler)+np.asarray(delta)[[3,4,5]]
    cr,sr=np.cos(roll),np.sin(roll);cp,sp=np.cos(pitch),np.sin(pitch);cy,sy=np.cos(yaw),np.sin(yaw)
    Rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    Ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    Rz=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    dRx=np.array([[0,0,0],[0,-sr,-cr],[0,cr,-sr]])
    dRy=np.array([[-sp,0,cp],[0,0,0],[-cp,0,-sp]])
    dRz=np.array([[-sy,-cy,0],[cy,-sy,0],[0,0,0]])
    R=Rz@Ry@Rx
    deriv=np.stack([Rz@Ry@dRx,Rz@dRy@Rx,dRz@Ry@Rx])
    x=np.asarray(source)@R.T+np.asarray(seed_t)+np.asarray(delta)[:3]
    return x, np.einsum('rij,nj->nri',deriv,np.asarray(source),optimize=True),R

def objective(delta,source,field,seed_euler,seed_t,mode,details=False):
    x,dr,R=pose_points(source,seed_euler,seed_t,delta)
    value,gx,stat=field.score(x,mode)
    gradient=np.r_[-np.sum(gx,axis=0),-np.einsum('ni,nri->r',gx,dr,optimize=True)]
    return (-value,gradient,stat) if details else (-value,gradient)
