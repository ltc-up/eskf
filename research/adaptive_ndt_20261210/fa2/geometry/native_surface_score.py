"""FA2 geometry modulation on exact native NDT DIRECT7 responses."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

RES=1.5
OFF7=np.asarray([[0,0,0],[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]],dtype=np.int32)

def build_components(points,voxel=RES,min_points=4,max_planarity=.15,min_linearity=.05,normal_knn=16,normal_cosine=.8,sigma_floor=.05,radius=1.5):
    """Exact FA1 stable-normal/RP2 component rule, with map-only MAD bandwidth."""
    p=np.asarray(points,dtype=np.float64);p=p[np.isfinite(p).all(axis=1)];bins=np.floor(p/voxel).astype(np.int64)
    tree=cKDTree(p);kk=min(max(6,int(normal_knn)),len(p));_,near=tree.query(p,k=kk);nb=p[near];mu=nb.mean(axis=1);cen=nb-mu[:,None,:];cov=np.einsum('nki,nkj->nij',cen,cen)/kk;ev,U=np.linalg.eigh(cov)
    stable=(ev[:,1]>1e-12)&(ev[:,2]>1e-12)&(ev[:,0]/np.maximum(ev[:,1],1e-12)<max_planarity);pn=U[:,:,0]
    groups={}
    for i,b in enumerate(bins):groups.setdefault(tuple(b),[]).append(i)
    comps=[];counts={'map_points':len(p),'voxel_count':len(groups),'stable_normal_points':int(stable.sum()),'unstable_normal_points':int((~stable).sum()),'normal_clusters':0,'below_min_points':0,'nonplanar_or_degenerate':0,'below_linearity':0,'ambiguous_multilayer_components':0,'accepted_components':0,'voxels_without_component':0}
    for key,ids in groups.items():
        clusters=[]
        for i in ids:
            if not stable[i]:continue
            n=pn[i];best=-1;bestdot=normal_cosine
            for ci,c in enumerate(clusters):
                dot=abs(float(n@c['axis']))
                if dot>bestdot:bestdot=dot;best=ci
            if best<0:clusters.append({'axis':n.copy(),'ids':[i]})
            else:
                c=clusters[best];aligned=n if n@c['axis']>=0 else -n;c['ids'].append(i);c['axis']+=aligned;c['axis']/=np.linalg.norm(c['axis'])
        counts['normal_clusters']+=len(clusters);accepted=0
        for c in clusters:
            if len(c['ids'])<min_points:counts['below_min_points']+=1;continue
            a=p[c['ids']];m=a.mean(axis=0);C=(a-m).T@(a-m)/len(a);eig,V=np.linalg.eigh(C)
            if eig[1]<=1e-12 or eig[2]<=1e-12 or eig[0]<-1e-10 or eig[0]/eig[1]>max_planarity:counts['nonplanar_or_degenerate']+=1;continue
            if eig[1]/eig[2]<min_linearity:counts['below_linearity']+=1;continue
            n=V[:,0];res=(a-m)@n;order=np.sort(res);gaps=np.diff(order);split=np.where((gaps>=.01)&(np.arange(len(gaps))+1>=4)&(len(order)-np.arange(len(gaps))-1>=4))[0]
            if len(split):counts['ambiguous_multilayer_components']+=1;continue
            med=float(np.median(res));mad=float(1.4826*np.median(np.abs(res-med)));sigma=max(float(sigma_floor),mad)
            comps.append({'key':np.asarray(key,dtype=np.int32),'mean':m,'normal':n,'sigma':sigma,'radius':float(radius),'point_count':int(len(a)),'map_mad_m':mad,'raw_covariance_eigenvalues_m2':eig.tolist()});accepted+=1;counts['accepted_components']+=1
        if accepted==0:counts['voxels_without_component']+=1
    return comps,counts

class NativeSurfaceScore:
    def __init__(self,native_export,components,source,resolution=RES):
        self.data=native_export;self.resolution=resolution;self.source=np.asarray(source,dtype=np.float64);self.d1=float(native_export['gauss_d1']);self.d2=float(native_export['gauss_d2'])
        cells=native_export['gaussian_cells'];self.keys=np.asarray([g['key'] for g in cells],dtype=np.int32);self.means=np.asarray([g['mean'] for g in cells],dtype=np.float64);self.icov=np.asarray([g['inverse_covariance_row_major'] for g in cells],dtype=np.float64).reshape(-1,3,3);self.counts=np.asarray([g['point_count'] for g in cells],dtype=np.int32);self.key_to_cell={tuple(k):i for i,k in enumerate(self.keys)}
        if len(self.key_to_cell)!=len(self.keys):raise ValueError('duplicate native Gaussian key')
        c_by={}
        for c in components:c_by.setdefault(tuple(c['key']),[]).append(c)
        self.max_components=max(map(len,c_by.values())) if c_by else 1
        self.patch_ids=np.full((len(cells),self.max_components),-1,dtype=np.int32);self.patch_weights=np.zeros_like(self.patch_ids,dtype=np.float64);self.patches=[]
        for key,cs in c_by.items():
            cell=self.key_to_cell.get(key)
            if cell is None:continue
            start=len(self.patches);self.patches.extend(cs);n=sum(c['point_count'] for c in cs)
            for j,c in enumerate(cs):self.patch_ids[cell,j]=start+j;self.patch_weights[cell,j]=c['point_count']/n
        self.patch_mean=np.asarray([c['mean'] for c in self.patches]);self.patch_normal=np.asarray([c['normal'] for c in self.patches]);self.patch_sigma=np.asarray([c['sigma'] for c in self.patches]);self.patch_radius=np.asarray([c['radius'] for c in self.patches]);self.amp=-self.d1
        self.identity_stats=self.identity_audit(self.data['point_support'])

    def _associations(self,x):
        base=np.floor(x/self.resolution).astype(np.int32);ids=np.full((len(x),len(OFF7)),-1,dtype=np.int32)
        for k,off in enumerate(OFF7):ids[:,k]=[self.key_to_cell.get(tuple(b+off),-1) for b in base]
        return ids

    def identity_audit(self,point_support):
        if not point_support:
            return {'point_count':0,'direct7_identity_mismatch_points':0,'direct7_pair_count_python':0,'direct7_pair_count_native':0,'max_native_response_reproduction_error':0.0,'p99_native_response_reproduction_error':0.0}
        mismatches=0;pair_count=0;response_errors=[];pts=np.asarray([p['world'] for p in point_support]);ids=self._associations(pts)
        for i,p in enumerate(point_support):
            got={tuple(np.floor(np.asarray(a['mean'])/self.resolution).astype(int)) for a in p['associations']};pred={tuple(self.keys[j]) for j in ids[i] if j>=0};mismatches+=got!=pred;pair_count+=len(got);response=0.
            for j in ids[i]:
                if j<0:continue
                d=pts[i]-self.means[j];q=d@self.icov[j]@d;response+=self.amp*np.exp(-.5*self.d2*q)
            response_errors.append(abs(response-float(p['response_sum'])))
        result={'point_count':len(point_support),'direct7_identity_mismatch_points':int(mismatches),'direct7_pair_count_python':int(pair_count),'direct7_pair_count_native':int(sum(len(p['associations']) for p in point_support)),'max_native_response_reproduction_error':float(max(response_errors)),'p99_native_response_reproduction_error':float(np.percentile(response_errors,99))}
        if mismatches:raise ValueError(f'DIRECT7 identity mismatch at native terminal: {mismatches} points')
        return result

    def score_gradient(self,source,seed_p,seed_R,delta,geometric=True):
        source=np.asarray(source,dtype=np.float64);w=np.asarray(delta[3:],float);Q=Rotation.from_rotvec(w).as_matrix();R=Q@seed_R;p=seed_p+delta[:3];rot=source@R.T;x=rot+p;ids=self._associations(x);pi,pj=np.where(ids>=0);ci=ids[pi,pj]
        d=x[pi]-self.means[ci];b=np.einsum('nij,nj->ni',self.icov[ci],d);q=np.einsum('ni,ni->n',d,b);s=self.amp*np.exp(-.5*self.d2*q);gs=-self.d2*s[:,None]*b
        gate=np.ones_like(s);gg=np.zeros_like(gs)
        if geometric and self.patches:
            patch=self.patch_ids[ci];pw=self.patch_weights[ci];valid=patch>=0;safe=np.maximum(patch,0);dx=x[pi,None,:]-self.patch_mean[safe];nn=self.patch_normal[safe];rr=np.einsum('nki,nki->nk',dx,nn);vv=dx-rr[:,:,None]*nn;tn2=np.einsum('nki,nki->nk',vv,vv);rad=self.patch_radius[safe];u=tn2/(rad*rad);inside=valid&(u<1.);h=np.where(inside,(1.-u)**2,0.);gh=np.where(inside[:,:,None],(-4.*(1.-u)/(rad*rad))[:,:,None]*vv,0.);sig=self.patch_sigma[safe];z=.5*(rr/sig)**2*h;f=np.exp(-z);gz=(rr/(sig*sig)*h)[:,:,None]*nn+.5*(rr/sig)[:,:,None]**2*gh;gf=-f[:,:,None]*gz
            ww=np.where(valid,pw,0.);sumw=ww.sum(axis=1);mod=(ww*f).sum(axis=1);gmod=(ww[:,:,None]*gf).sum(axis=1);has=sumw>0;gate[has]=mod[has]/sumw[has];gg[has]=gmod[has]/sumw[has,None]
        pair_score=s*gate;pair_g=gs*gate[:,None]+s[:,None]*gg;score=float(pair_score.sum());gx=np.zeros_like(source);np.add.at(gx,pi,pair_g);grad_t=gx.sum(axis=0)
        from research.adaptive_ndt_20261210.fa1.optimization.patch_registration import left_jacobian,skew
        Jrot=-np.einsum('nij,jk->nik',np.asarray([skew(v) for v in rot]),left_jacobian(w));grad_r=np.einsum('ni,nij->j',gx,Jrot)
        return score,np.r_[grad_t,grad_r],{'covered_source_points':int(np.count_nonzero(np.any(ids>=0,axis=1))),'native_pairs':int(len(pi)),'geometrically_modulated_pairs':int(np.count_nonzero(gate<1-1e-12)),'support_fraction':float(np.mean(np.any(ids>=0,axis=1))),'score_native_pair_sum':float(s.sum()),'score_after_geometry_gate':score}
