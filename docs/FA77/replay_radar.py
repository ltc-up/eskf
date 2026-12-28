"""FA77 first Loop44 departure, original four-Radar R0 fit, no ZUPT.
Frozen physical Header replay. Original record-time metadata retained but
online arrival order and DelayedReplay are not reproduced."""
import sys,math,csv,sqlite3,struct,collections,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments')
FA76=ROOT/'FA76_vehicle_20261228'
sys.path.insert(0,str(FA76))
import real_windows as rw
import replay as rp
O=rw.O['l44']
END=205.
R0=ROOT/'FA26_R.wxp5J2ew/paired_frames.csv'
TOP=['/sensor/radar_'+s+'/points' for s in ('front','back','left','right')]
def radar_records():
    database=Path('/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3')
    c=sqlite3.connect('file:'+str(database)+'?mode=ro&immutable=1',uri=True)
    # Read only CDR header prefix and timestamp, not the point payload;
    # physical identities precede retrospective sorting.
    found=dict(c.execute("select name,id from topics where name like '/sensor/radar_%/points'"))
    actual={}
    for i,name in enumerate(TOP):
        for recv,raw in c.execute('select timestamp,substr(data,5,8) from messages where topic_id=? and timestamp between ? and ? order by timestamp',(found[name],O-1000000000,O+int((END+1)*1e9))):
            s,n=struct.unpack('<iI',raw); actual.setdefault((i,s*10**9+n),recv)
    out=[];audit=[];counts=collections.Counter()
    for rr in csv.DictReader(open(R0)):
        if rr['model']!='R0' or int(rr['mask'])!=15 or not 0<=float(rr['t'])<=END:continue
        ts=[int(rr['t'+str(i)]) for i in range(4)]
        r=[actual.get((i,t)) for i,t in enumerate(ts)]
        ok=int(rr['axes'])==3 and max(ts)-min(ts)<=5000000 and all(a is not None for a in r)
        counts['archive_valid' if ok else 'not_qualified_or_identity_missing']+=1
        if not ok:continue
        # R0 uses front Header, four physical tuples retained. Actual arrival at
        # latest sensor receipt; no timestamp compensation or fake IMU.
        v=np.array([float(rr['x']),float(rr['y']),float(rr['third'])])
        out.append((ts[0],12,max(r),v))
        audit.append(dict(header_ns=ts[0],record_ns=max(r),back_ns=ts[1],left_ns=ts[2],right_ns=ts[3],sync_ms=(max(ts)-min(ts))/1e6,receive_delay_ms=(max(r)-ts[0])/1e6,vx=v[0],vy=v[1],wz=v[2],points=int(rr['n'])))
    assert out and len({x[0] for x in out})==len(out)
    with open('RADAR_INPUT.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(audit[0]),lineterminator='\n');w.writeheader();w.writerows(audit)
    print('Radar raw identity',counts,flush=True)
    return out
class RadarModel(rw.RealModel):
    def __init__(self,*args,radar=False,**kw):
        super().__init__(*args,**kw);self.radar=radar;self.last_k_y=-10**18;self.last_r=-10**18
        self.rv=np.array([math.inf,math.inf]);self.rlog=[];self.hold_evidence=False;self.hold_ns=150000000;self.rfy=0.;self.rfy_mean=0.;self.imu_window=collections.deque();self.mean_hold=False
    def ingest(self,t,i,v):
        if i!=12:
            if i==0:
                self.imu_window.append((t,float(v[4])))
                while self.imu_window and t-self.imu_window[0][0]>50000000:self.imu_window.popleft()
            old=self.count['opt_y']
            super().ingest(t,i,v)
            if self.count['opt_y']>old:self.last_k_y=t
            return
        if not self.radar:return
        self.predict(t)
        cause='ACCEPT'
        if t-self.last_k_y<=100000000:cause='KISTLER_PRIORITY'
        elif t-self.imu_t>30000000:cause='IMU_STALE'
        elif t-self.wt>100000000:cause='WHEEL_STALE'
        elif np.linalg.norm(v[:2])>1 or np.linalg.norm(self.x[3:5])>1 or abs(self.w)>1 or abs(v[1])>.5:cause='LOW_SPEED_GUARD'
        else:
            h=np.zeros((1,self.n));h[0,4]=1
            r=np.array([v[1]-self.x[4]])
            # Former FA34 R0 vy fixed std 0.1 m/s. No fusion of vx or wz.
            if self.update(h,r,np.array([[.01]]),10.827566,'radar_y'):
                self.vt[1]=t;self.last_r=t;self.rv=v[:2].copy();self.rfy=self.force[1];self.rfy_mean=float(np.mean([v for _,v in self.imu_window])) if self.imu_window else self.rfy
            else:cause='NIS_REJECT'
        self.count['radar_'+cause]+=1
        self.rlog.append((t,cause,*v,*self.x[3:5],self.status,t-self.last_k_y))
    def axial_evidence(self,t):
        fresh=(t-self.imu_t<=50000000 and t-self.wt<=100000000 and t-self.vt[0]<=100000000)
        optical=(self.status==0 and t-self.status_t<=250000000 and t-self.last_k_y<=100000000 and abs(self.last_y)<.02)
        age=t-self.last_r
        # 60 ms physical scan cadence, a single missed scan gives ~120 ms.
        # Keep ALREADY qualified map-information mode for up to 150 ms
        # only while fresh physical evidence agrees. No repeated radar update;
        # speed axis still expires at the unchanged 100 ms.
        mean_now=float(np.mean([v for _,v in self.imu_window])) if self.imu_window else self.force[1]
        consistent=(abs(mean_now-self.rfy_mean)<.04 and abs(self.force[1]-self.rfy)<.2) if self.mean_hold else abs(self.force[1]-self.rfy)<.04
        hold=(self.hold_evidence and 100000000<age<=self.hold_ns and self.axial_since is not None and
              t-self.axial_since>=250000000 and consistent and abs(self.x[4])<.02)
        radar=(self.radar and (age<=100000000 or hold) and t-self.last_k_y>100000000 and abs(self.rv[1])<.02 and abs(self.rv[0])<.1)

        rolling=(self.ready_since is not None and t-self.nhc_accepted<=75000000 and t>=self.hold_until)
        return fresh and self.wmax<.15 and abs(self.x[3])<.10 and np.linalg.norm(self.rate())<.09 and (optical or radar or rolling)
def seed(h,q,bg,ba,P):
    y,p,r=Rotation.from_quat(q[3:7]).as_euler('ZYX')
    m=RadarModel('causal_taper',int(h),np.r_[q[:2],y,q[7:9],bg[2]],p,r,bg,ba,legacy=True)
    if P is not None:m.P=P.copy()
    return m
def run(label,l,mode,radar,events,ref,bg,ba,P):
    h=ref['h'];sel=np.flatnonzero((h-O>=round(l*1e9))&(h-O<=int(END*1e9)));h=h[sel];q=ref['x'][sel]
    assert len(h)>0;t0=int(h[0])
    m=seed(t0,q[0],bg,ba,P);m.mode=mode;m.radar=radar;m.hold_evidence=label.endswith(('_radar_hold','_radar_hold250','_radar_holdmean'));m.hold_ns=250000000 if label.endswith(('_radar_hold250','_radar_holdmean')) else 150000000;m.mean_hold=label.endswith('_radar_holdmean')
    e=[r for r in events if t0-1000000000<=r[0]<=h[-1]];m.warm_metadata(e)
    j=0
    while j<len(e) and e[j][0]<=t0:
        et,i,r,v=e[j];j+=1
        if i==11:m.raw_t=et;m.raw_valid=bool(np.isfinite(v[0]) and 0<=v[0]<=409.5);m.wmax=rp.RADIUS*np.max(np.abs(v))
        elif i==4 and m.raw_valid:m.w=float(v[0]);m.wt=et
    rows=[];eig=1.
    for i,t in enumerate(h):
        while j<len(e) and e[j][0]<=t:
            et,ty,r,v=e[j];j+=1
            if et>=m.t:m.ingest(et,ty,v)
        m.predict(int(t))
        if i%100==0:eig=min(eig,float(np.linalg.eigvalsh(m.P)[0]))
        rows.append(np.r_[m.x,np.diag(m.P),m.bud,m.fix,int(t-m.imu_t<=50000000),int(t-m.vt[0]<=100000000),int(t-m.last_r<=100000000),int(t-m.last_k_y<=100000000),int(m.axial_since is not None and t-m.axial_since>=250000000 and m.axial_evidence(t))])
    a=np.asarray(rows);assert np.isfinite(a).all() and eig>=-1e-9
    np.savez(f'{label}.npz',h=h,x=a)
    with open(f'{label}_radar.csv','w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['h','decision','rvx','rvy','rwz','post_vx','post_vy','status','kistler_age_ns']);w.writerows(m.rlog)
    res=dict(label=label,start=(t0-O)*1e-9,samples=len(h),min_sampled_eigenvalue=eig,counts=dict(m.count))
    Path(f'{label}.json').write_text(json.dumps(res,indent=2));print(res,flush=True)
if __name__=='__main__':
    rw.W={'l44':[(4.,END)]};events,counts,legacy=rw.load('l44');assert legacy
    # Same real sensor extrinsics, source semantics and historical native NDT.
    events+=radar_records()
    rank={2:0,11:1,0:2,1:3,3:4,4:4,12:5,7:6}
    events.sort(key=lambda z:(z[0],rank[z[1]],z[2]))
    ref=np.load(rw.E/'l44_trace0.npz')
    entry=np.load(FA76/'l44_66_entry_cov.npz')
    # Two matched entry histories: qualified native covariance at 66 s and
    # first native publication at 4.772 s (initial P sensitivity, zero biases).
    for start,bg,ba,P,tag in [(66.,entry['bg'],entry['ba'],entry['P'],'66'),(4.,np.zeros(3),np.zeros(3),None,'start')]:
        for arm,mode,radar in [('off','causal_taper',False),('radar_map','contact',True),('radar_taper','causal_taper',True)]:
            run(tag+'_'+arm,start,mode,radar,events,ref,bg,ba,P)
