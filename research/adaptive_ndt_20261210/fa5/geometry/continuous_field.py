"""Finite-support, normalized squared geometry proxy with complete derivatives.

This is a research implementation. Every nonzero component is queried through an
exact KD-tree radius search; a voxel hash or top-K cannot silently truncate it.
"""
from dataclasses import dataclass
import time
import numpy as np
from scipy.spatial import cKDTree

RADIUS_M = 2.0
POINT_RADIUS_M = .75
EPSILON = 1e-4
CAP_M2 = .25


@dataclass
class QueryResult:
    cost: np.ndarray
    gradient: np.ndarray
    supported: np.ndarray
    plane_used: np.ndarray
    line_used: np.ndarray
    point_used: np.ndarray
    pair_count: int
    query_ms: float
    # Optional (source indices, selected plane normals, normalized weights).
    plane_terms: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None


def _compact(delta, radius):
    u = np.einsum('ij,ij->i', delta, delta) / (radius * radius)
    b = np.where(u < 1., (1. - u) ** 4 * (4. * u + 1.), 0.)
    dbdu = np.where(u < 1., -20. * u * (1. - u) ** 3, 0.)
    gb = (2. * dbdu / (radius * radius))[:, None] * delta
    return b, gb


def _cap(squared):
    return CAP_M2 * squared / (CAP_M2 + squared)


def _smoothstep(s):
    t = np.minimum(1., s / EPSILON)
    h = t*t*(3.-2.*t)
    dh = np.where(s < EPSILON, 6.*t*(1.-t)/EPSILON, 0.)
    return h, dh


def _structures_transitive(centers, metrics, kinds):
    """Conservative map-only local connectivity; distinct parallel layers stay apart."""
    n = len(centers)
    parent = np.arange(n)
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    if n == 0:
        return parent
    tree = cKDTree(centers)
    for ia, ib in tree.query_pairs(RADIUS_M, output_type='ndarray'):
        if kinds[ia] != kinds[ib]:
            continue
        if kinds[ia] == 0:
            na, nb = metrics[ia], metrics[ib]
            dot = abs(float(na @ nb))
            if dot < .95:
                continue
            if max(abs(float(na @ (centers[ia]-centers[ib]))),
                   abs(float(nb @ (centers[ia]-centers[ib])))) >= .01:
                continue
        else:
            ua, ub = metrics[ia], metrics[ib]
            if abs(float(ua @ ub)) < .95:
                continue
            delta = centers[ia]-centers[ib]
            if max(np.linalg.norm(delta - (delta@ua)*ua),
                   np.linalg.norm(delta - (delta@ub)*ub)) >= .05:
                continue
        parent[find(ib)] = find(ia)
    roots = np.asarray([find(i) for i in range(n)])
    return np.unique(roots, return_inverse=True)[1]


def _structures_consistent(centers, metrics, kinds):
    """Connect local elements without merging incompatible co-supported geometry.

    A query can see two centers less than 2*RADIUS_M apart.  Local edge
    compatibility alone is not transitive: a path outside that query can join
    two distinct layers.  Keep every such incompatible pair in separate groups.
    """
    n = len(centers)
    if n == 0:
        return np.empty(0, int)

    # Canonical geometry order makes the constrained merges independent of the
    # caller's component order.  Exact duplicates are one vertex but retain all
    # their original terms in the field query.
    axes = metrics.copy()
    major = np.argmax(np.abs(axes), axis=1)
    axes *= np.where(axes[np.arange(n), major] < 0., -1., 1.)[:, None]
    rows, original_to_vertex = np.unique(
        np.column_stack((kinds, centers, axes)), axis=0, return_inverse=True)
    vertex_kinds = rows[:, 0].astype(np.int8)
    vertex_centers = rows[:, 1:4]
    vertex_axes = rows[:, 4:7]
    count = len(rows)
    parent = np.arange(count)
    members = [{i} for i in range(count)]
    forbidden = [set() for _ in range(count)]

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def compatible(ia, ib):
        if vertex_kinds[ia] != vertex_kinds[ib]:
            return False
        delta = vertex_centers[ia] - vertex_centers[ib]
        if vertex_kinds[ia] == 0:
            na, nb = vertex_axes[ia], vertex_axes[ib]
            dot = abs(float(na @ nb))
            if dot < .95:
                return False
            return max(abs(float(na @ delta)), abs(float(nb @ delta))) < .01
        else:
            ua, ub = vertex_axes[ia], vertex_axes[ib]
            if abs(float(ua @ ub)) < .95:
                return False
            return max(np.linalg.norm(delta - (delta@ua)*ua),
                       np.linalg.norm(delta - (delta@ub)*ub)) < .05

    edges = []
    tree = cKDTree(vertex_centers)
    for ia, ib in tree.query_pairs(2.*RADIUS_M, output_type='ndarray'):
        distance = float(np.linalg.norm(vertex_centers[ia]-vertex_centers[ib]))
        if distance >= 2.*RADIUS_M or vertex_kinds[ia] != vertex_kinds[ib]:
            continue
        if compatible(ia, ib):
            if distance <= RADIUS_M:
                edges.append((distance, int(ia), int(ib)))
        else:
            forbidden[ia].add(int(ib))
            forbidden[ib].add(int(ia))

    for _, ia, ib in sorted(edges):
        ra, rb = find(ia), find(ib)
        if ra == rb or not forbidden[ra].isdisjoint(members[rb]):
            continue
        if len(members[ra]) < len(members[rb]):
            ra, rb = rb, ra
        parent[rb] = ra
        members[ra].update(members[rb])
        forbidden[ra].update(forbidden[rb])
        members[rb].clear()
        forbidden[rb].clear()

    roots = np.asarray([find(i) for i in original_to_vertex])
    return np.unique(roots, return_inverse=True)[1]


def _structures(centers, metrics, kinds, grouping='transitive'):
    if grouping == 'transitive':
        return _structures_transitive(centers, metrics, kinds)
    if grouping == 'consistent':
        return _structures_consistent(centers, metrics, kinds)
    raise ValueError(f'unknown structure grouping: {grouping}')


class ContinuousGeometryField:
    """Components are actual map-fitted planes/lines; optional real-map point fallback."""
    def __init__(self, components, native_export=None, map_points=None, add_lines=False,
                 grouping='transitive'):
        start = time.perf_counter()
        c = [dict(z) for z in components]
        if add_lines and map_points is not None:
            c.extend(self._line_components(np.asarray(map_points, float)))
        self.centers = np.asarray([z['mean'] for z in c], float).reshape(-1, 3)
        self.kinds = np.asarray([0 if 'normal' in z else 1 for z in c], np.int8)
        self.axes = np.asarray([z.get('normal', z.get('line_axis')) for z in c], float).reshape(-1, 3)
        if len(self.axes):
            self.axes /= np.linalg.norm(self.axes, axis=1)[:, None]
        self.structure = _structures(self.centers, self.axes, self.kinds, grouping)
        self.tree = cKDTree(self.centers) if len(c) else None
        self.n_structures = int(self.structure.max()+1) if len(c) else 0
        self.native_mean = np.zeros_like(self.centers)
        self.native_icov = np.zeros((len(c),3,3))
        self.has_native = np.zeros(len(c), bool)
        self.d2 = 1.
        if native_export is not None:
            self.d2 = float(native_export['gauss_d2'])
            ndt = {tuple(g['key']):g for g in native_export['gaussian_cells']}
            for i,z in enumerate(c):
                g = ndt.get(tuple(z['key']))
                if g is None: continue
                self.native_mean[i] = g['mean']
                self.native_icov[i] = np.asarray(g['inverse_covariance_row_major'],float).reshape(3,3)
                self.has_native[i] = True
        self.map_points = None if map_points is None else np.asarray(map_points,float)
        self.point_tree = cKDTree(self.map_points) if self.map_points is not None and len(self.map_points) else None
        self.precompute_ms = (time.perf_counter()-start)*1000.
        self.storage_bytes = sum(a.nbytes for a in (self.centers,self.kinds,self.axes,self.structure,
                                                     self.native_mean,self.native_icov,self.has_native))

    @staticmethod
    def _line_components(points):
        bins = np.floor(points/1.5).astype(np.int32)
        _,inv = np.unique(bins,axis=0,return_inverse=True)
        out = []
        for v in np.unique(inv):
            a=points[inv==v]
            if len(a)<4:continue
            cen=a.mean(0)
            eig,U=np.linalg.eigh((a-cen).T@(a-cen)/len(a))
            if eig[2]<1e-12 or eig[1]/eig[2]>=.05:continue
            out.append({'key':np.floor(cen/1.5).astype(int).tolist(),
                        'mean':cen,'line_axis':U[:,2]})
        return out

    def _pairs(self,x):
        if self.tree is None:return np.empty(0,int),np.empty(0,int)
        neighbors=self.tree.query_ball_point(x,RADIUS_M)
        counts=np.fromiter((len(v) for v in neighbors),int,count=len(x))
        pi=np.repeat(np.arange(len(x)),counts)
        ci=np.fromiter((j for row in neighbors for j in row),int,count=int(counts.sum()))
        return pi,ci

    def query(self, x, arm='G2', *, plane_diagnostics=False):
        if arm not in ('G0', 'G1', 'G2', 'G3', 'G3S', 'G3S_LEGACY', 'G4'):
            raise ValueError(f'unknown geometry arm: {arm}')
        if plane_diagnostics and arm not in ('G0', 'G1'):
            raise ValueError('plane diagnostics require G0 or G1')
        terms = None
        start=time.perf_counter()
        x=np.asarray(x,float).reshape(-1,3)
        n=len(x)
        out=np.full(n,CAP_M2)
        gout=np.zeros((n,3))
        supported=np.zeros(n,bool)
        plane_used=np.zeros(n,bool)
        line_used=np.zeros(n,bool)
        point_used=np.zeros(n,bool)
        best_h=np.zeros(n)
        best_gh=np.zeros((n,3))
        pi,ci=self._pairs(x)
        if len(pi):
            d=x[pi]-self.centers[ci]
            b,gb=_compact(d,RADIUS_M)
            nz=b>0
            pi,ci,d,b,gb=pi[nz],ci[nz],d[nz],b[nz],gb[nz]
            rr=np.einsum('ij,ij->i',d,self.axes[ci])
            is_line=self.kinds[ci]==1
            loss=np.where(is_line,np.einsum('ij,ij->i',d,d)-rr*rr,rr*rr)
            grad_loss=np.where(is_line[:,None],2*(d-rr[:,None]*self.axes[ci]),
                               2*rr[:,None]*self.axes[ci])
            if arm=='G0':
                # Closest finite reliable point-to-plane or line element.
                use=~is_line
                idx=np.where(use)[0]
                if len(idx):
                    jj=idx[np.argsort(pi[idx]*1e9+loss[idx],kind='stable')]
                    # Choose the minimum full bounded element cost, not center distance.
                    h,dh=_smoothstep(b[jj]); ell=_cap(loss[jj]);dl=CAP_M2**2/(CAP_M2+loss[jj])**2
                    ec=h*ell+(1-h)*CAP_M2
                    gc=h[:,None]*dl[:,None]*grad_loss[jj]+((ell-CAP_M2)*dh)[:,None]*gb[jj]
                    order=np.lexsort((ec,pi[jj]))
                    chosen=jj[order[np.unique(pi[jj[order]],return_index=True)[1]]]
                    # Re-evaluate chosen items in their own original index order.
                    hc,dhc=_smoothstep(b[chosen]);lc=_cap(loss[chosen]);dc=CAP_M2**2/(CAP_M2+loss[chosen])**2
                    out[pi[chosen]]=hc*lc+(1-hc)*CAP_M2
                    gout[pi[chosen]]=hc[:,None]*dc[:,None]*grad_loss[chosen]+((lc-CAP_M2)*dhc)[:,None]*gb[chosen]
                    supported[pi[chosen]]=hc>=1-1e-12
                    plane_used[pi[chosen]]=True
                    if plane_diagnostics:
                        full=hc>=1-1e-12
                        terms=(pi[chosen[full]],self.axes[ci[chosen[full]]],np.ones(np.count_nonzero(full)))
            else:
                a=b.copy();ga=gb.copy()
                if arm in ('G2','G3','G3S','G3S_LEGACY','G4') and self.has_native.any():
                    valid=self.has_native[ci]
                    delta=x[pi[valid]]-self.native_mean[ci[valid]]
                    idelta=np.einsum('nij,nj->ni',self.native_icov[ci[valid]],delta)
                    q=np.einsum('ij,ij->i',delta,idelta)
                    log_response=-.5*self.d2*q
                    exp=np.exp(np.maximum(log_response,-35.))
                    response_derivative=(log_response>-35.).astype(float)
                    ga[valid]=exp[:,None]*ga[valid]-(self.d2*a[valid]*exp*response_derivative)[:,None]*idelta
                    a[valid]*=exp
                nonzero=a>0
                pi,ci,a,ga,loss,grad_loss,b,gb=(v[nonzero] for v in (pi,ci,a,ga,loss,grad_loss,b,gb))
                if len(pi):
                    key=pi.astype(np.int64)*self.n_structures+self.structure[ci]
                    uniq,inv=np.unique(key,return_inverse=True)
                    count=len(uniq)
                    S=np.bincount(inv,weights=a,minlength=count)
                    T=np.bincount(inv,weights=a*loss,minlength=count)
                    dS=np.stack([np.bincount(inv,weights=ga[:,k],minlength=count) for k in range(3)],axis=1)
                    dT=np.stack([np.bincount(inv,weights=ga[:,k]*loss+a*grad_loss[:,k],minlength=count) for k in range(3)],axis=1)
                    support_S=np.bincount(inv,weights=b,minlength=count)
                    support_dS=np.stack([np.bincount(inv,weights=gb[:,k],minlength=count) for k in range(3)],axis=1)
                    F=T/S
                    dF=(dT-F[:,None]*dS)/S[:,None]
                    h,dh=_smoothstep(support_S);ell=_cap(F);dl=CAP_M2**2/(CAP_M2+F)**2
                    ec=h*ell+(1-h)*CAP_M2
                    gc=h[:,None]*dl[:,None]*dF+((ell-CAP_M2)*dh)[:,None]*support_dS
                    gi=(uniq//self.n_structures).astype(int)
                    order=np.lexsort((ec,gi))
                    selected=order[np.unique(gi[order],return_index=True)[1]]
                    better=ec[selected]<out[gi[selected]]
                    selected=selected[better]
                    out[gi[selected]]=ec[selected]
                    gout[gi[selected]]=gc[selected]
                    supported[gi[selected]]=h[selected]>=1-1e-12
                    if arm == 'G3S_LEGACY':
                        best_h[gi[selected]]=h[selected]
                        best_gh[gi[selected]]=dh[selected,None]*support_dS[selected]
                    elif arm == 'G3S' and self.point_tree is not None:
                        # Independently evaluate the best-supported structure.
                        # Max of continuous masses is continuous, unlike the
                        # mass of the minimum-loss structure. Do not pool
                        # incompatible weak structures into one strong one.
                        by_support=np.lexsort((-support_S,gi))
                        strongest=by_support[np.unique(gi[by_support],return_index=True)[1]]
                        best_h[gi[strongest]]=h[strongest]
                        best_gh[gi[strongest]]=dh[strongest,None]*support_dS[strongest]
                    # Attribute selected structure to its first component type.
                    first=np.full(count,len(ci),int);np.minimum.at(first,inv,np.arange(len(ci)))
                    plane_used[gi[selected]]=self.kinds[ci[first[selected]]]==0
                    line_used[gi[selected]]=self.kinds[ci[first[selected]]]==1
                    if plane_diagnostics:
                        groups=np.zeros(count,bool)
                        groups[selected]=supported[gi[selected]] & plane_used[gi[selected]]
                        keep=groups[inv]
                        terms=(pi[keep],self.axes[ci[keep]],a[keep]/S[inv[keep]])
        if arm in ('G3','G3S','G3S_LEGACY','G4') and self.point_tree is not None:
            dist,idx=self.point_tree.query(x,k=1)
            d=x-self.map_points[idx]
            b,gb=_compact(d,POINT_RADIUS_M)
            q=np.einsum('ij,ij->i',d,d)
            h,dh=_smoothstep(b);ell=_cap(q);dl=CAP_M2**2/(CAP_M2+q)**2
            pc=h*ell+(1-h)*CAP_M2
            pg=h[:,None]*dl[:,None]*2*d+((ell-CAP_M2)*dh)[:,None]*gb
            if arm in ('G3S', 'G3S_LEGACY'):
                # A fully supported structure disables the point branch.
                # In the repaired arm, ties in the support or cost selector
                # may still have different one-sided derivatives.
                pg=(1-best_h)[:,None]*pg+(CAP_M2-pc)[:,None]*best_gh
                pc=best_h*CAP_M2+(1-best_h)*pc
            choose=pc<out
            out[choose]=pc[choose];gout[choose]=pg[choose]
            supported[choose]=h[choose]>=1-1e-12
            plane_used[choose]=False;line_used[choose]=False;point_used[choose]=True
        return QueryResult(out,gout,supported,plane_used,line_used,point_used,int(len(pi)),
                           (time.perf_counter()-start)*1000.,terms)
