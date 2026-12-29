"""Common physical-event contract. SIM-only; GT is never read in this module.
Selected velocity inventory is frozen using causally available raw metadata,
not a filter posterior. Use same inventory in ideal and arrival treatments.
"""
import math,struct,csv,collections,pathlib,json,sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=pathlib.Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments')
REF=ROOT/'FA75_delivery';O=1798110232532066000
L=np.array([1.465,-.172,.353]);K=np.array([3.157,0,.497]);RADIUS=.30672
F=struct.Struct('<qqii10d'); G=struct.Struct('<qq')
FAULT=((.10,46.13),(76.54,97.54),(122.50,140.59),(192.72,198.42),(228.65,253.06),(377.97,412.0))
# Types: 0 IMU,1 wheel,2 optical,3 NDT. flags optical axes.
def read_raw(case):
    z=[]
    with open(REF/f'{case}.in','rb') as f:
        while hd:=f.read(24):
            r,t,i,n=struct.unpack('<qqii',hd);b=f.read(n)
            if i==0:v=struct.unpack_from('<3d72x3d',b,132)
            elif i==1:v=struct.unpack_from('<2d',b,100)+(struct.unpack_from('<d',b,124)[0],)
            elif i==2:v=(1 if case=='fault' and any(l<=(t-O)*1e-9<=u for l,u in FAULT) else b[29],)
            elif i==3:v=struct.unpack_from('<4d',b,20)
            elif i==6:v=struct.unpack_from('<f',b,28)
            elif i==7:
                v=struct.unpack_from('<7d',b,20);cov=struct.unpack_from('<36d',b,76)
                if not all(map(math.isfinite,v+cov)) or any(a<=0 or a>=lim for a,lim in zip(cov[::7],[100]*3+[50]*3)):continue
            else:continue
            if not all(map(math.isfinite,v)):continue
            z.append((r,t,i,np.asarray(v)))
    return sorted(z,key=lambda a:a[0])
def skew(v):
    a,b,c=v;return np.array([[0.,-c,b],[c,0.,-a],[-b,a,0.]])
def seed(case,raw):
    a=np.load(REF/f'{case}_C_state.npz');b=np.load(REF/f'{case}_C_pub0.npz')
    j=np.searchsorted(a['t'],b['h'][0]);t=int(a['t'][j]);state=a['x'][j];R=a['R'][j];P=a['P'][j]
    imu=next((v for r,h,i,v in reversed(raw) if i==0 and h<=t),None)
    assert imu is not None
    y,p,ro=Rotation.from_matrix(R).as_euler('ZYX')
    rear=state[0]-R@L; vb=R.T@state[1]-np.cross(imu[:3]-state[2],L)
    J=np.zeros((6,15));J[:2,:2]=np.eye(2);J[:2,6:9]=(R@skew(L))[:2]
    J[2,6:9]=[0,math.sin(ro)/math.cos(p),math.cos(ro)/math.cos(p)]
    J[3:5,3:6]=R.T[:2];J[3:5,6:9]=skew(R.T@state[1])[:2];J[3:5,9:12]=-skew(L)[:2];J[5,11]=1.
    p6=J@P@J.T
    np.savez(f'{case}_seed.npz',h=t,nom=state,R=R,P=P,held=imu,p6=p6,x6=np.r_[rear[:2],y,vb[:2],state[2,2]],tilt=[p,ro])
    with open(f'{case}_seed.txt','w') as f:
        f.write(str(t)+'\n');np.savetxt(f,np.r_[state.ravel(),R.ravel(),P.ravel(),imu][None],fmt='%.17g')
    return t
def common_inventory(case,raw,npz=None,high_dropout=False,speed_noise=False,extra_delay=False):
    # Actual receive-side input selection. Immutable per-event ownership.
    # High-speed fault selection based on raw optical speed, not GT.
    last_status=(-10**18,-1);lk=-10**18;last_x=-10**18;last_opt_vx=math.inf
    last_w=(-10**18,0.,0.,0.);steer=0.;records=[];metrics=collections.Counter()
    rng=np.random.default_rng(781)
    dropped_until=-10**18;drop_starts=0
    for r,t,i,v in raw:
        if i==0:records.append((t,r,0,0,v))
        elif i==2:
            if t>last_status[0]:last_status=(t,int(v[0]))
        elif i==6:steer=float(v[0])
        elif i==3:
            w=RADIUS*np.mean(v[2:])*math.cos(1.10430802e-4*steer)
            mx=RADIUS*np.max(abs(v));med=RADIUS*np.median(v)
            last_w=(t,w,mx,med)
            if abs(t-last_x)<=100000000 and last_opt_vx>=1.:metrics['wheel_suppressed']+=1
            else:records.append((t,r,1,1,np.array([w,mx,med])))
        elif i==1:
            if high_dropout and drop_starts<4 and v[0]>=25 and (t>dropped_until+20_000_000_000):
                dropped_until=t+800_000_000;drop_starts+=1
            good=(t>lk and last_status[1]==0 and abs(t-last_status[0])<=250000000 and
                  not(abs(v[2])<.001 and abs(last_w[1])>5 and abs(t-last_w[0])<=100000000) and t>dropped_until)
            lk=max(lk,t)
            if not good:metrics['optical_invalid']+=1;continue
            last_opt_vx=v[0]
            axes=3 if v[0]>=1 or abs(t-last_w[0])>100000000 else 2
            v=v.copy()
            if speed_noise:
                # Fixed preregistered sensitivity, not claimed measured calibration.
                v[:2]+=rng.normal(0,.05,2)
            if axes&1:last_x=t
            if extra_delay:r+=30_000_000
            records.append((t,r,2,axes,v[:2]))
        elif i==7:records.append((t,r,3,0,v.copy()))
    metrics['dropout_bursts']=drop_starts
    return records,metrics
def map_policy(raw,records):
    # Measurement-only qualification, at 100 Hz IMU Header. For the
    # Kistler-failed case require wheel, fresh IMU and quiet body motion;
    # independent previous NDT displacement veto at map epochs. No GT label.
    # Policy is fixed for all four arms, not a production stop detector.
    per={i:sorted([(h,r,v) for r,h,j,v in raw if j==i]) for i in (0,1,2,3,7)}
    def arr(i):
        h=np.array([a[0] for a in per[i]],dtype='i8')
        r=np.array([a[1] for a in per[i]],dtype='i8')
        v=np.array([a[2] for a in per[i]])
        return h,r,v
    ih,ir,imu=arr(0);wh,wr,wheel=arr(3);kh,kr,opt=arr(1);sh,sr,st=arr(2);mh,mr,nd=arr(7)
    def causal(h,r,v,ts,rs):
        j=np.searchsorted(h,ts,'right')-1
        if j<0:return None,None
        while j>=0 and r[j]>rs:j-=1
        if j<0:return None,None
        return int(h[j]),v[j]
    # For each map observation, use prior physical samples actually received
    # by its receive time. No later event may influence that immutable row.
    last_q=False;since=0;last_mh=0;dist=0.;rows=[];out=[]
    for t,r,ty,fl,v in records:
        if ty!=3:out.append((t,r,ty,fl,v));continue
        ready=True;checks=[];speeds=[]
        # Six 50ms-spaced samples across preceding 0.25s.
        for dt in (250,200,150,100,50,0):
            h=t-dt*1000000
            hi,ii=causal(ih,ir,imu,h,r);hw,ww=causal(wh,wr,wheel,h,r);hk,kk=causal(kh,kr,opt,h,r);hs,ss=causal(sh,sr,st,h,r)
            if hi is None or hw is None or h-hi>50000000 or h-hw>100000000:
                ready=False;continue
            wm=RADIUS*np.max(abs(ww));speed=RADIUS*np.mean(ww[2:]);speeds.append(speed)
            quiet=np.linalg.norm(ii[:3])<.09 and abs(np.linalg.norm(ii[3:])-9.80665)<.25
            optical=(hk is not None and hs is not None and h-hk<=100000000 and abs(hk-hs)<=250000000 and ss[0]==0)
            vv=kk[:2]-np.cross(ii[:3],K)[:2] if optical else np.zeros(2)
            check=wm<.15 and abs(speed)<.1 and quiet and (not optical or abs(vv[1])<.02)
            ready=ready and check;checks.append(ii[4])
        ready=ready and len(checks)==6 and max(checks)-min(checks)<.08
        # A preceding causal NDT pair may veto real movement, not supply a
        # synthetic zero observation. Current measurement never defines gate.
        h0,v0=causal(mh,mr,nd,t-500000000,r);h1,v1=causal(mh,mr,nd,t-1,r)
        if h0 is None or h1 is None or h1-h0<200000000 or np.linalg.norm(v1[:2]-v0[:2])>.12:ready=False
        speed=float(abs(speeds[-1])) if speeds else 0.
        if last_mh:dist+=speed*max(0.,(t-last_mh)*1e-9)
        last_mh=t
        if ready:since=t;dist=0.;last_q=True;f=0.
        elif last_q:
            f=1.-math.exp(-max(dist/.30,(t-since)*1e-9/1.0))
            f=max(.01,min(f,1.))
            if f>=.99:last_q=False;f=1.
        else:f=1.
        angle=Rotation.from_quat(v1[3:] if v1 is not None else v[3:]).as_euler('ZYX')[0]
        scale=1+9*math.exp(-speed/.1) if ready else 1.
        rows.append((t,r,int(ready),scale,f,angle))
        out.append((t,r,ty,fl,np.r_[v,scale,f,angle]))
    return out,rows
def write(case,raw,variant='base'):
    t0=seed(case,raw)
    records,metrics=common_inventory(case,raw,high_dropout=variant=='dropout',speed_noise=variant=='noise_delay',extra_delay=variant=='noise_delay')
    records,policy=map_policy(raw,records)
    records=[a for a in records if a[0]>t0]
    imus=sorted((t,r) for t,r,i,fl,v in records if i==0)
    ih=np.array([a[0] for a in imus],dtype='i8');ir=np.array([a[1] for a in imus],dtype='i8')
    # Capture actual output on original selected Bosch Header/receive epochs.
    assert np.all(np.diff(ih)>0) and np.all(np.diff(ir)>=0)
    stem=case+'_'+variant
    for timing in ('ideal','arrival'):
        events=[];blocked=0
        for h,r,i,fl,v in records:
            if timing=='ideal':delivery=h
            else:
                j=np.searchsorted(ih,h)
                if j>=len(ih):blocked+=1;continue
                delivery=max(r,int(ir[j])) # wait for actual future IMU coverage
            events.append((h,delivery,i,fl,v))
        events.sort(key=lambda a:(a[1],0 if a[2]==0 else 1,a[0],a[2]))
        with open(f'{stem}_{timing}.bin','wb') as f:
            for h,r,i,fl,v in events:f.write(F.pack(h,r,i,fl,*np.r_[v,np.zeros(10-len(v))]))
        with open(f'{stem}_{timing}_grid.bin','wb') as f:
            for h,r in imus:f.write(G.pack(h,h if timing=='ideal' else r))
        print(stem,timing,len(events),collections.Counter(a[2] for a in events),len(imus),'blocked',blocked,flush=True)
    with open(stem+'_policy.csv','w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['h','r','qualified','finite_scale','f','yaw']);w.writerows(policy)
    pathlib.Path(stem+'_inventory.json').write_text(json.dumps(dict(metrics,qual_scans=sum(a[2] for a in policy),total_map=len(policy)),indent=2))
if __name__=='__main__':
    for case in ['sim_closed','fault']:
        a=read_raw(case);write(case,a)
    a=read_raw('sim_closed')
    for variant in ['dropout','noise_delay']:write('sim_closed',a,variant)
