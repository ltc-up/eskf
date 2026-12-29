"""FA78 rear-axle model with bounded, physical-Header replay.
No ground truth, no future measurements, no repeated velocity observations.
"""
import sys, pathlib, struct, math, copy, bisect, csv, collections, json
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parent.parent/'FA76_vehicle_20261228'))
import replay as rp
F=struct.Struct('<qqii10d');G=struct.Struct('<qq')
HORIZON=500_000_000
# Match native filter's generic 99.9% gates.
NIS={1:10.827566,2:13.815511,3:16.266236}
def clone(m):
    n=copy.copy(m)
    for k,v in vars(m).items():
        if isinstance(v,(np.ndarray,list,dict)):setattr(n,k,v.copy())
    return n
class Model(rp.Model):
    def __init__(self,seed,policy,ablation):
        super().__init__('contact',int(seed['h']),seed['x6'],*seed['tilt'],seed['nom'][2],seed['nom'][3])
        self.P=seed['p6'].copy();self.omega=seed['held'][:3].copy();self.force=seed['held'][3:].copy();self.imu_t=self.t
        self.policy=policy;self.ablation=ablation;self.x_owner=-1
        if ablation=='no_vy':self.zero_vy()
    def zero_vy(self):
        # Diagnostic projection to a five-dimensional submanifold, not a full
        # production 5D implementation. No direct lateral observation retained.
        self.x[4]=0.;self.P[4,:]=0.;self.P[:,4]=0.;self.P[4,4]=1e-15
        self.vt[1]=self.t
    def predict(self,t):
        if self.ablation=='no_vy':self.zero_vy();self.vt[1]=t
        if self.ablation=='no_tilt':
            # Isolate horizontal projection only using a modified parent
            # predict routine derived directly from the archived source.
            predict_no_projection(self,t)
        else:super().predict(t)
        if self.ablation=='no_vy':self.zero_vy()
    def apply(self,h,i,flags,v):
        assert h>=self.t
        if i==0:
            self.ingest(h,0,v[:6]);return
        self.predict(h)
        if i==1:
            self.w,self.wmax,self.wt=v[0],v[1],h
            if self.x_owner==h:self.count['wheel_owner']+=1;return
            if self.observe_vel(v[0],0,'wheel',False,v[0]==0):self.x_owner=h
        elif i==2:
            axes=[j for j in range(2) if flags&(1<<j) and not(j==0 and self.x_owner==h) and not(j==1 and self.ablation=='no_vy')]
            if not axes:return
            z=v[:2]-rp.cross(self.rate(),rp.K)[:2]
            rr=z[axes]-self.x[3+np.asarray(axes)]
            if max(abs(rr))>5.:self.count['optical_physical_reject']+=1;return
            H=np.zeros((len(axes),6))
            for k,j in enumerate(axes):
                H[k,3+j]=1.;H[k,5]=rp.K[1] if j==0 else -rp.K[0]
            var=np.array([.26+(.01**2/3 if v[j]==0 else 0.) for j in axes])
            if self.update(H,rr,np.diag(var),NIS[len(axes)],'optical'):
                for j in axes:self.vt[j]=h;self.count['optical_axis_'+str(j)]+=1
                if 0 in axes:self.x_owner=h
                if 1 in axes:self.last_y=z[1]
        elif i==3:
            yaw,pitch,roll=Rotation.from_quat(v[3:7]).as_euler('ZYX')
            H=np.zeros((3,6));H[:3,:3]=np.eye(3)
            r=np.r_[v[:2]-self.x[:2],rp.angle(yaw-self.x[2])]
            R=np.diag([rp.RPOS,rp.RPOS,rp.RYAW])
            if np.linalg.norm(r[:2])>5 or abs(r[2])>math.radians(5):self.count['map_physical_reject']+=1;return
            S=H@self.P@H.T+R
            nis=r@np.linalg.solve(S,r)
            if not np.isfinite(nis) or nis>NIS[3]:self.count['map_nis_reject']+=1;return
            U=np.array([math.cos(v[9]),math.sin(v[9])]);N=np.array([-U[1],U[0]])
            f=-1. if self.policy=='finite' else v[8]
            if f==0.:
                H=np.vstack([U@H[:2],H[2]]);r=np.r_[U@r[:2],r[2]];R=np.diag([rp.RPOS,rp.RYAW]);label='map_projected'
            else:
                mult=v[7] if f<0 else 1/f
                R[:2,:2]+=rp.RPOS*(mult-1.)*np.outer(N,N);label='map_full' if mult==1. else 'map_discount'
            if self.update(H,r,R,float('inf'),label):self.pitch,self.roll=pitch,roll
        else:raise ValueError(i)
        if self.ablation=='no_vy':self.zero_vy()
    def row(self,h,r):
        yaw=self.x[2];c,s=math.cos(yaw),math.sin(yaw);p,ro=self.pitch,self.roll
        ct,st,cr,sr=math.cos(p),math.sin(p),math.cos(ro),math.sin(ro)
        if self.ablation=='no_tilt':ct,st,cr,sr=1.,0.,1.,0.
        M=np.array([[c*ct,c*st*sr-s*cr],[s*ct,s*st*sr+c*cr]])
        w=M@self.x[3:5]
        return [h,r,*self.x[:2],float('nan'),yaw,p,ro,*self.x[3:5],float('nan'),*w,self.x[5],math.sqrt(self.P[0,0]),math.sqrt(self.P[1,1])]
# Exact source substitution solely of M, keeping tilt in inertial and gyro terms.
import inspect,textwrap
source=textwrap.dedent(inspect.getsource(rp.Model.predict))
old='M=np.array([[c*ctheta,c*stheta*sphi-s*cphi],[s*ctheta,s*stheta*sphi+c*cphi]])'
assert source.count(old)==1
exec(source.replace('def predict(', 'def predict_no_projection(').replace(old,'M=np.array([[c,-s],[s,c]])'),rp.__dict__)
predict_no_projection=rp.predict_no_projection
class History:
    def __init__(self,m):
        self.base=clone(m);self.keys=[];self.events=[];self.states=[]
        self.seq=0;self.replayed=0;self.late=0;self.dropped=0;self.total=0
    def ingest(self,event):
        h,r,i,flags,*v=event
        self.seq+=1;self.total+=1
        if h<=self.base.t:self.dropped+=1;return
        key=(h,i,self.seq)
        j=bisect.bisect_right(self.keys,key)
        if j<len(self.keys):self.late+=1
        self.keys.insert(j,key);self.events.insert(j,(h,i,flags,np.array(v)))
        m=clone(self.base if j==0 else self.states[j-1])
        del self.states[j:]
        for e in self.events[j:]:
            m.apply(*e);self.states.append(clone(m));self.replayed+=1
        cutoff=self.keys[-1][0]-HORIZON
        n=bisect.bisect_left(self.keys,(cutoff,-1,-1))
        if n:
            self.base=self.states[n-1];del self.keys[:n];del self.events[:n];del self.states[:n]
    def at(self,h):
        j=bisect.bisect_right(self.keys,(h,99,10**15))-1
        s=self.states[j] if j>=0 else self.base
        return s if s.t==h else None
    def current(self):return self.states[-1] if self.states else self.base
def run(seedfile,events,grid,out,policy,ablation='none'):
    m=Model(np.load(seedfile),policy,ablation);hist=History(m);total=missing=0;min_eig=1.
    with open(events,'rb') as ef,open(grid,'rb') as gf,open(out,'w') as of:
        writer=csv.writer(of);writer.writerow('h r x y z yaw pitch roll vx vy vz world_vx world_vy bgz sigma_x sigma_y'.split())
        def read():
            b=ef.read(F.size);return F.unpack(b) if b else None
        row=read()
        while b:=gf.read(G.size):
            h,r=G.unpack(b)
            while row is not None and row[1]<=r:
                hist.ingest(row);row=read()
            s=hist.at(h);total+=1
            if s is None:missing+=1;continue
            if total%100==0:
                min_eig=min(min_eig,np.linalg.eigvalsh(s.P)[0])
                assert np.isfinite(s.x).all() and min_eig>=-1e-9
            writer.writerow(s.row(h,r))
    # Final posterior, for timing-invariance check at equal delivered inventories.
    s=hist.current()
    np.savez(out+'.final.npz',h=s.t,x=s.x,P=s.P,pitch=s.pitch,roll=s.roll)
    print(json.dumps(dict(events=hist.total,reprop_steps=hist.replayed,late=hist.late,too_old=hist.dropped,missing_outputs=missing,counts=dict(s.count),min_eig_sample=min_eig)),flush=True)
if __name__=='__main__':run(*sys.argv[1:])
