"""FA76 independent rear-axle kinematic research filter; physical Header replay only.
No GT import or future FA75 state. SIM decoder is intentionally SIM-specific.
"""
import struct, math, sys, csv, collections, pathlib, time, json
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=pathlib.Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments')
REF=ROOT/'FA75_delivery'
O=1798110232532066000
L=np.array([1.465,-.172,.353]); K=np.array([3.157,0,.497])
# From SIM extrinsics and source, not truth. Existing fixed measurement variances.
RVEL=.26; RPOS=.25; RYAW=(math.pi/180)**2; RADIUS=.30672
FAULT=((.10,46.13),(76.54,97.54),(122.50,140.59),(192.72,198.42),(228.65,253.06),(377.97,412.0))
QX=9.; QY=1.; QG=.002**2; QB=(.0001)**2
# Explicit sensitivity experiment, not fitted/validated NDT covariance.
BVAR=.16; TAU=5.
def angle(x): return math.atan2(math.sin(x),math.cos(x))
def cross(a,b):
    return np.array((a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]))
def load_raw(case):
    a=[]; counts=collections.Counter()
    with (REF/(case+'.in')).open('rb') as f:
        while head:=f.read(24):
            r,t,i,n=struct.unpack('<qqii',head);b=f.read(n)
            assert len(b)==n
            # Header sort is offline, not receive-order/DelayedReplay validation.
            if i==0: v=struct.unpack_from('<3d72x3d',b,132)
            elif i==1:v=struct.unpack_from('<2d',b,100)+(struct.unpack_from('<d',b,124)[0],)
            elif i==2:v=(1 if case=='fault' and any(l<=(t-O)*1e-9<=r for l,r in FAULT) else b[29],)
            elif i==3:v=struct.unpack_from('<4d',b,20)
            elif i==6:v=struct.unpack_from('<f',b,28)
            elif i==7:
                pv=struct.unpack_from('<7d',b,20);cov=struct.unpack_from('<36d',b,76)
                if not all(map(math.isfinite,pv+cov)) or np.linalg.norm(pv[3:])<.1 or any(c<=0 or c>=lim for c,lim in zip(cov[::7],[100]*3+[50]*3)):continue
                yaw,pitch,roll=Rotation.from_quat(pv[3:]).as_euler('ZYX')
                v=(*pv[:2],yaw,pitch,roll)
            else:continue
            counts[i]+=1
            a.append((t,i,r,np.asarray(v)))
    # Status/steering and IMU before speeds, map after, on exact same Header.
    rank={2:0,6:1,0:2,1:3,3:4,7:5}
    a.sort(key=lambda z:(z[0],rank[z[1]],z[2]))
    return a,counts
def init(case,mode):
    ref=np.load(REF/(case+'_C_pub0.npz')); t=int(ref['h'][0]);p=ref['x'][0]
    sr=np.load(REF/(case+'_C_state.npz'))
    j=np.searchsorted(sr['t'],t,'right')-1;assert j>=0
    bg=sr['x'][j,2];ba=sr['x'][j,3]
    yaw,pitch,roll=Rotation.from_quat(p[3:7]).as_euler('ZYX')
    # Fair common START state only; the later native state is not used.
    return Model(mode,t,np.r_[p[:2],yaw,p[7:9],bg[2]],pitch,roll,bg,ba),ref['h']
class Model:
    def __init__(self,mode,t,x,pitch,roll,bg,ba):
        self.mode=mode;self.t=t;self.x=np.r_[x,[0.,0.]] if mode=='colored' else x.copy()
        self.n=len(self.x); self.I=np.eye(self.n)
        self.P=np.diag([.5**2,.5**2,.03**2,.2**2,.2**2,.02**2]+([BVAR,BVAR] if self.n==8 else []))
        self.pitch,self.roll=pitch,roll;self.bg=bg.copy();self.ba=ba.copy()
        self.omega=np.zeros(3);self.force=np.array([0,0,9.80665]);self.alpha=np.zeros(3)
        self.imu_t=-10**18;self.status=-1;self.status_t=-10**18
        self.steer=0.;self.w=-10.;self.wt=-10**18
        self.vt=[-10**18,-10**18]; self.optx=-10**18
        self.last={};self.count=collections.Counter();self.ready_since=None;self.ref_force=None;self.hold_until=0;self.nhc_last=-10**18;self.nhc_accepted=-10**18;self.last_y=float("inf");self.wmax=float("inf");self.axial_since=None;self.taper_on=False;self.taper_dist=0.;self.taper_t=0
        self.bud=np.zeros(2);self.fix=np.zeros(2)
    def rate(self):
        return self.omega-np.r_[self.bg[:2],self.x[5]]
    def predict(self,t):
        dt=(t-self.t)*1e-9
        if dt<=0:return
        x=self.x;F=self.I.copy();Q=np.zeros_like(F)
        rate=self.rate() if t-self.imu_t<=50000000 else np.zeros(3)
        cphi,sphi=math.cos(self.roll),math.sin(self.roll)
        ctheta,stheta=math.cos(self.pitch),math.sin(self.pitch)
        fac=cphi/max(.7,ctheta);yawrate=(rate[1]*sphi+rate[2]*cphi)/max(.7,ctheta)
        active=np.array([t-vt>100000000 for vt in self.vt],dtype=float)
        a=np.zeros(2)
        # Optional conditional acceleration fallback. NDT tilt is held, not used for
        # acceleration integration when that axis has fresh direct velocity.
        if self.mode not in ('vel','sep_vel','axial','nomap') and t-self.imu_t<=50000000 and active.any():
            grav=9.80665*np.array([stheta,-sphi*ctheta,-cphi*ctheta])
            a=(self.force-self.ba+grav-cross(self.alpha,L)-cross(rate,cross(rate,L))-cross(rate,np.r_[x[3:5],0.]))[:2]*active
            F[3,4]+=dt*active[0]*rate[2];F[4,3]-=dt*active[1]*rate[2]
            F[3,5]-=dt*active[0]*x[4];F[4,5]+=dt*active[1]*x[3]
        head=x[2]+yawrate*dt*.5;c,s=math.cos(head),math.sin(head)
        # Horizontal projection of body vx,vy with latest accepted tilt.
        M=np.array([[c*ctheta,c*stheta*sphi-s*cphi],[s*ctheta,s*stheta*sphi+c*cphi]])
        dM=np.array([[-M[1,0],-M[1,1]],[M[0,0],M[0,1]]])
        vv=x[3:5]+a*dt*.5; dp=M@vv*dt
        x[:2]+=dp;x[2]=angle(x[2]+yawrate*dt);x[3:5]+=a*dt
        self.bud+=dp
        if self.taper_on:self.taper_dist+=float(np.linalg.norm(dp))
        F[:2,2]=dM@vv*dt;F[:2,3:5]=M*dt;F[:2,5]=-F[:2,2]*dt*.5*fac;F[2,5]=-dt*fac
        q=np.diag([QX,QY])
        Q[:2,:2]=M@q@M.T*dt**3/3;Q[:2,3:5]=M@q*dt**2/2;Q[3:5,:2]=Q[:2,3:5].T
        Q[3:5,3:5]=q*dt;Q[2,2]=QG*dt;Q[5,5]=QB*dt
        if self.n==8:
            rho=math.exp(-dt/TAU);x[6:]*=rho;F[6:,6:]*=rho;Q[6:,6:]=self.I[6:,6:]*BVAR*(1-rho*rho)
        self.P=F@self.P@F.T+Q; self.t=t
    def update(self,h,r,R,gate,label):
        # Joint measurement, Joseph update; no position-gain clipping.
        PH=self.P@h.T;S=h@PH+R
        if len(r)==1:
            inv=1./S[0,0];nis=r[0]**2*inv;G=PH*inv
        else:
            z=np.linalg.solve(S,r);nis=r@z;G=np.linalg.solve(S,PH.T).T
        if not np.isfinite(nis) or nis>gate:
            self.count[label+'_reject']+=1;return False
        # Factorized local/global diagnostic (consider-state restricted gain).
        # Keep the full P and use the actual restricted gain in Joseph form.
        if self.mode.startswith('sep_'):
            if label=='map_xy':G[2:,:]=0.
            elif label=='map_yaw':G[:2,:]=0.;G[3:5,:]=0.
            else:G[:3,:]=0.
        dx=G@r;self.x+=dx;self.x[2]=angle(self.x[2]);self.fix+=dx[:2]
        A=self.I-G@h;self.P=A@self.P@A.T+G@R@G.T;self.P=(self.P+self.P.T)*.5
        self.count[label]+=1;return True
    def observe_vel(self,z,axis,source,lever=False,zero=False):
        h=np.zeros((1,self.n));h[0,3+axis]=1
        if lever:h[0,5]=K[1] if axis==0 else -K[0]
        # z already lever-compensated with the current bias; Jacobian is forward measurement.
        r=np.array([z-self.x[3+axis]])
        if abs(r[0])>5. or (source=='wheel' and abs(z)<.2 and abs(self.x[3])>2.):
            self.count[source+'_physical_reject']+=1;return False
        var=RVEL+( (.01 if lever else RADIUS*.025)**2/3 if zero else 0.)
        if self.update(h,r,np.array([[var]]),10.827566,source):
            self.vt[axis]=self.t;return True
        return False
    def ingest(self,t,i,v):
        if t<=self.last.get(i,-10**18):return
        self.last[i]=t;self.predict(t)
        if i==0:
            if self.imu_t>0:
                dt=(t-self.imu_t)*1e-9
                if 0<dt<=.05:self.alpha=.85*self.alpha+.15*(v[:3]-self.omega)/dt
            self.omega=v[:3];self.force=v[3:];self.imu_t=t
            if self.mode in ('contact','axial_contact','causal_axial','causal_taper'):
                # Existing FA75-scale revocable rolling prior, only when direct vy
                # is unavailable. No wheel-zero static lock; vx remains free.
                rate=self.rate()
                ay=self.force[1]-self.ba[1]-9.80665*math.sin(self.roll)*math.cos(self.pitch)-rate[2]*self.x[3]
                eligible=(t-self.vt[1]>100000000 and t-self.wt<=100000000 and abs(self.w)<1.
                          and np.linalg.norm(rate)<.09 and abs(ay)<.2 and abs(self.x[4])<.04 and t>=self.hold_until)
                if self.ref_force is not None and abs(self.force[1]-self.ref_force)>.04:
                    eligible=False;self.hold_until=t+1000000000
                if not eligible:
                    self.ready_since=None;self.ref_force=None
                else:
                    if self.ready_since is None:self.ready_since=t;self.ref_force=self.force[1]
                    if t-self.ready_since>=250000000 and t-self.nhc_last>=47500000:
                        h=np.zeros((1,self.n));h[0,4]=1.
                        if self.update(h,np.array([-self.x[4]]),np.array([[.02**2]]),10.827566,'nhc'):self.nhc_accepted=t
                        self.nhc_last=t
                if self.mode in ('causal_axial','causal_taper'):
                    if self.axial_evidence(t):
                        if self.axial_since is None:self.axial_since=t
                    else:self.axial_since=None
        elif i==2:self.status=int(v[0]);self.status_t=t
        elif i==6:self.steer=v[0]
        elif i==1:
            if self.status!=0 or t-self.status_t>250000000:return
            if abs(v[2])<.001 and t-self.wt<=100000000 and abs(self.w)>5:return
            if t-self.imu_t>50000000:return
            vv=v[:2]-cross(self.rate(),K)[:2]
            if v[0]>=1 or t-self.wt>100000000:
                if self.observe_vel(vv[0],0,'opt_x',True,v[0]==0):self.optx=t
            if self.observe_vel(vv[1],1,'opt_y',True,v[1]==0):self.last_y=vv[1]
        elif i==3:
            self.w=RADIUS*np.mean(v[2:])*math.cos(1.10430802e-4*self.steer);self.wt=t; self.wmax=RADIUS*np.max(np.abs(v))
            if t-self.optx>100000000:self.observe_vel(self.w,0,'wheel',False,self.w==0)
        elif i==7:
            h=np.zeros((3,self.n));h[:3,:3]=np.eye(3)
            if self.n==8:h[:2,6:]=np.eye(2)
            r=v[:3]-h@self.x;r[2]=angle(r[2])
            if np.linalg.norm(r[:2])>5 or abs(r[2])>math.radians(5):
                self.count['map_physical_reject']+=1;return
            if self.mode=='causal_taper':
                qual=self.axial_since is not None and t-self.axial_since>=250000000 and self.axial_evidence(t)
                U=np.array([math.cos(self.x[2]),math.sin(self.x[2])]);N=np.array([-U[1],U[0]])
                if qual:
                    self.taper_on=True;self.taper_dist=0.;self.taper_t=t
                    HH=np.vstack([U@h[:2],h[2]]);rr=np.array([U@r[:2],r[2]])
                    ok=self.update(HH,rr,np.diag([RPOS,RYAW]),13.816,'map_axial')
                else:
                    # New views earn new lateral map information. Time also restores
                    # it during evidence loss even when displacement is unavailable.
                    f=1.-math.exp(-max(self.taper_dist/.30,(t-self.taper_t)*1e-9/1.0)) if self.taper_on else 1.
                    f=max(.01,min(f,1.))
                    HH=np.vstack([U@h[:2],N@h[:2],h[2]]);rr=np.array([U@r[:2],N@r[:2],r[2]])
                    ok=self.update(HH,rr,np.diag([RPOS,RPOS/f,RYAW]),16.266,'map_taper' if f<.99 else 'map')
                    if f>=.99:self.taper_on=False
                if ok:self.pitch,self.roll=v[3:5]
                return
            if (self.mode in ('axial','nomap','axial_contact') and any(l<=(t-O)*1e-9<=u for l,u in ((78,97),(123,140.59),(193.22,198.42),(229.15,253.06),(378.47,411.44)))) or (self.mode=='causal_axial' and self.axial_since is not None and t-self.axial_since>=250000000 and self.axial_evidence(t)):
                # Offline intervention only; no future measurement/GT value used.
                # Do not deploy this fixed schedule as a detector.
                U=np.array([math.cos(self.x[2]),math.sin(self.x[2])])
                if self.mode in ('axial','axial_contact','causal_axial'):
                    HH=np.vstack([U@h[:2],h[2]])
                    rr=np.array([U@r[:2],r[2]])
                    ok=self.update(HH,rr,np.diag([RPOS,RYAW]),13.816,'map_axial')
                else:
                    ok=self.update(h[2:],r[2:],np.array([[RYAW]]),10.827566,'map_yaw_only')
                if ok:self.pitch,self.roll=v[3:5]
            elif self.mode.startswith('sep_'):
                a=self.update(h[:2],r[:2],np.eye(2)*RPOS,13.816,'map_xy')
                b=self.update(h[2:],r[2:],np.array([[RYAW]]),10.827566,'map_yaw')
                if a and b:self.pitch,self.roll=v[3:5]
            elif self.update(h,r,np.diag([RPOS-(BVAR if self.n==8 else 0)]*2+[RYAW]),16.266,'map'):
                self.pitch,self.roll=v[3:5]
    def axial_evidence(self,t):
        # This is a qualification for WHICH MAP INFORMATION to use, not a stop lock.
        fresh=(t-self.imu_t<=50000000 and t-self.wt<=100000000 and t-self.vt[0]<=100000000)
        optical=(self.status==0 and t-self.status_t<=250000000 and t-self.vt[1]<=100000000 and abs(self.last_y)<.02)
        rolling=(self.ready_since is not None and t-self.nhc_accepted<=75000000 and t>=self.hold_until)
        return fresh and self.wmax<.15 and abs(self.x[3])<.10 and np.linalg.norm(self.rate())<.09 and (optical or rolling)
    def warm_metadata(self,events):
        # Past-only sensor metadata for initialization. No pre-start measurement update.
        for t,i,r,v in events:
            if t>self.t:break
            if i==0:self.omega=v[:3];self.force=v[3:];self.imu_t=t
            elif i==2:self.status=int(v[0]);self.status_t=t
            elif i==6:self.steer=v[0]
            elif i==3:self.w=RADIUS*np.mean(v[2:]);self.wt=t
def run(case,mode,events,counts):
    m,h=init(case,mode);m.warm_metadata(events);j=0
    while j<len(events) and events[j][0]<=m.t:j+=1
    out=[];last_eig=1.
    start=time.monotonic()
    for i,t in enumerate(h):
        while j<len(events) and events[j][0]<=t:
            et,typ,r,v=events[j];j+=1
            if et>=m.t:m.ingest(et,typ,v)
        m.predict(int(t))
        if i%100==0:last_eig=min(last_eig,float(np.linalg.eigvalsh(m.P)[0]))
        out.append(np.r_[m.x[:6],np.diag(m.P)[:6],m.bud,m.fix,int(t-m.imu_t<=5e7),int(t-m.vt[0]<=1e8),int(t-m.vt[1]<=1e8),m.x[6:] if m.n==8 else [0,0]])
    a=np.array(out);assert np.isfinite(a).all() and last_eig>=-1e-9
    np.savez(f'{case}_{mode}.npz',h=h,x=a)
    result=dict(case=case,mode=mode,observations=dict(m.count),raw=dict(counts),n=len(h),min_eig_sample=last_eig,seconds=time.monotonic()-start)
    pathlib.Path(f'{case}_{mode}.json').write_text(json.dumps(result,indent=2))
    print(result,flush=True)
if __name__=='__main__':
    for case in sys.argv[1:] or ['sim_closed','fault']:
        events,counts=load_raw(case)
        for mode in ['vel','hybrid','colored','sep_vel','sep_hybrid']:run(case,mode,events,counts)
