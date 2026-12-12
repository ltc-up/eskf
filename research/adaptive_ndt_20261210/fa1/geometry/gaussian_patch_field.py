"""Research reference: bounded local-Gaussian surface patches.

The map is voxelized once. Reliable planar Gaussians define finite tangent disks;
query returns squared distance to the union of disks (nearest patch). No averaging
of signed planes occurs, so incompatible wall normals cannot cancel into a false
zero sheet. This is a CPU reference, not a production-optimized implementation.
"""
from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree

@dataclass
class PatchSet:
    means: np.ndarray
    normals: np.ndarray
    radius: float
    cells: int
    rejected: int

class GaussianPatchField:
    def __init__(self, points, voxel=0.8, min_points=6,
                 max_planarity_ratio=0.15, min_linearity_ratio=0.08,
                 neighbor_patches=32, normal_knn=16, normal_cosine=0.8):
        p=np.asarray(points,dtype=np.float64)
        p=p[np.isfinite(p).all(axis=1)]
        bins=np.floor(p/voxel).astype(np.int64)
        # Estimate fixed-map local normals first, then split mixed voxels by
        # sign-invariant normal direction. Edge neighborhoods with no stable
        # normal are omitted from the component statistics.
        tree_points=cKDTree(p)
        kk=min(max(6,int(normal_knn)),len(p))
        _,near=tree_points.query(p,k=kk)
        nb=p[near];mu_nb=nb.mean(axis=1)
        centered=nb-mu_nb[:,None,:]
        cov=np.einsum('nki,nkj->nij',centered,centered)/kk
        evs,Us=np.linalg.eigh(cov)
        stable=(evs[:,1]>1e-12)&(evs[:,2]>1e-12)&(evs[:,0]/np.maximum(evs[:,1],1e-12)<max_planarity_ratio)
        pn=Us[:,:,0]
        groups={}
        for i,b in enumerate(bins): groups.setdefault(tuple(b),[]).append(i)
        means=[];normals=[];rejected=0
        for ids in groups.values():
            valid=[i for i in ids if stable[i]]
            clusters=[]
            # Greedy deterministic RP^2 clustering; local normal sign is ignored.
            for i in valid:
                n=pn[i]
                best=-1;bestdot=float(normal_cosine)
                for ci,c in enumerate(clusters):
                    d=abs(float(n@c['axis']))
                    if d>bestdot:bestdot=d;best=ci
                if best<0:clusters.append({'axis':n.copy(),'ids':[i]})
                else:
                    c=clusters[best];aligned=n if n@c['axis']>=0 else -n
                    c['ids'].append(i);c['axis']+=aligned;c['axis']/=np.linalg.norm(c['axis'])
            accepted=0
            for c in clusters:
                if len(c['ids'])<min_points:continue
                a=p[c['ids']];m=a.mean(axis=0);C=(a-m).T@(a-m)/len(a)
                ev,U=np.linalg.eigh(C)
                if ev[1]<=1e-12 or ev[2]<=1e-12 or ev[0]<-1e-10:continue
                if ev[0]/ev[1]>max_planarity_ratio or ev[1]/ev[2]<min_linearity_ratio:continue
                means.append(m);normals.append(U[:,0]);accepted+=1
            if accepted==0:rejected+=1
        if not means: raise ValueError('no reliable planar Gaussian patches')
        self.patches=PatchSet(np.asarray(means),np.asarray(normals),
                              float(voxel),len(means),rejected)
        self.tree=cKDTree(self.patches.means)
        self.k=min(int(neighbor_patches),len(means))

    def query_energy_gradient(self, query):
        """Return E=.5 D^2 and grad(E); invalid query is NaN when no patches exist."""
        x=np.asarray(query,dtype=np.float64)
        shape=x.shape[:-1];flat=x.reshape(-1,3)
        _,ids=self.tree.query(flat,k=self.k)
        if self.k==1: ids=ids[:,None]
        delta=flat[:,None,:]-self.patches.means[ids]
        n=self.patches.normals[ids]
        dn=np.einsum('nki,nki->nk',delta,n)
        tang=delta-dn[...,None]*n
        tn=np.linalg.norm(tang,axis=2)
        excess=np.maximum(tn-self.patches.radius,0.)
        e2=dn*dn+excess*excess
        jj=np.argmin(e2,axis=1);ii=np.arange(len(flat))
        dnj=dn[ii,jj];tnj=tn[ii,jj];exj=excess[ii,jj]
        tangj=tang[ii,jj];nj=n[ii,jj]
        E=.5*e2[ii,jj];D=np.sqrt(e2[ii,jj])
        scale=np.divide(exj,tnj,out=np.zeros_like(exj),where=tnj>1e-15)
        G=dnj[:,None]*nj+scale[:,None]*tangj
        return E.reshape(shape),G.reshape(shape+(3,)),D.reshape(shape)

    def query(self, query):
        """Return unsigned distance to bounded patches and its energy-compatible gradient."""
        E,G,D=self.query_energy_gradient(query)
        grad=np.divide(G,D[...,None],out=np.zeros_like(G),where=D[...,None]>1e-12)
        return D,grad
