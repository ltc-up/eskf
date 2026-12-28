"""Real historical short-window diagnostics, not an online/failover implementation.
Use own real YAML, source-specific Wheel decoder, native entry state/biasses;
no GT and no GNSS fused. Score relative motion only.
"""
import csv, struct, math, pathlib, collections
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
import replay as rp
W={'l44':[(66,78),(150,190),(905,918)],'l7':[(952.627,972),(1001,1011),(1167,1178)]}
O={'l44':1763205419863639180,'l7':1791984957733924379}
E=rp.ROOT/'FA71_20261228'
class RealModel(rp.Model):
    def __init__(self,*args,legacy=False,**kw):
        super().__init__(*args,**kw);self.legacy=legacy;self.raw_t=-10**18;self.raw_fused=-10**18;self.raw_valid=False;self.var_w=.26
    def observe_vel(self,z,axis,source,lever=False,zero=False):
        # Do not import the SIM zero-code noise floor. Existing native base R.
        return super().observe_vel(z,axis,source,lever,False)
    def ingest(self,t,i,v):
        if i==11:
            self.predict(t);self.raw_t=t;self.raw_valid=bool(np.isfinite(v[0]) and 0<=v[0]<=409.5)
            self.wmax=rp.RADIUS*np.max(np.abs(v)) if np.isfinite(v).all() else math.inf
            return
        if i==4:
            self.predict(t)
            # approximation of native raw Header freshness/dedup gate; native
            # receive-steady semantics are NOT reproduced by Header replay.
            if not self.raw_valid or t-self.raw_t>100000000 or self.raw_t<=self.raw_fused or not np.isfinite(v).all() or v[1]<0:return
            self.w=float(v[0]);self.wt=t
            if t-self.optx>100000000 and self.observe_vel(self.w,0,'wheel',False,False):self.raw_fused=self.raw_t
            return
        return super().ingest(t,i,v)
def load(k):
    o=O[k];ys=yaml.safe_load((rp.REF/f'{k}.yaml').read_text())['/**']['ros__parameters']
    ex=ys['extrinsics'];rp.L=np.array(ex['imu_bosch'][:3]);rp.K=np.array(ex['kistler'][:3])
    rr=Rotation.from_quat(ex['imu_bosch'][3:]);legacy=ys['use_legacy_wheel_twist']
    assert Rotation.from_quat(ex['kistler'][3:]).magnitude()<1e-6
    out=[];counts=collections.Counter()
    with (rp.REF/f'{k}.in').open('rb') as f:
        while hd:=f.read(24):
            r,t,i,n=struct.unpack('<qqii',hd);b=f.read(n)
            if not any(l-1<=(t-o)*1e-9<=u+.1 for l,u in W[k]):continue
            if i==0:
                v=np.array(struct.unpack_from('<3d72x3d',b,132));v=np.r_[rr.apply(v[:3]),rr.apply(v[3:])]
            elif i==1:v=struct.unpack_from('<2d',b,100)+(struct.unpack_from('<d',b,124)[0],)
            elif i==2:v=(b[29],)
            elif i==3 and not legacy:v=struct.unpack_from('<4d',b,20)
            elif i==4 and legacy:v=(struct.unpack_from('<d',b,28)[0],struct.unpack_from('<d',b,76)[0])
            elif i==11 and legacy:v=struct.unpack_from('<4f',b,12)
            elif i==7:
                pv=struct.unpack_from('<7d',b,20);cov=struct.unpack_from('<36d',b,76)
                if not all(map(math.isfinite,pv+cov)) or any(c<=0 or c>=lim for c,lim in zip(cov[::7],[100]*3+[50]*3)):continue
                y,p,ro=Rotation.from_quat(pv[3:]).as_euler('ZYX');v=(*pv[:2],y,p,ro)
            else:continue
            out.append((t,i,r,np.asarray(v)));counts[i]+=1
    rank={2:0,11:1,0:2,1:3,3:4,4:4,7:5}
    out.sort(key=lambda z:(z[0],rank[z[1]],z[2]))
    return out,counts,legacy
def run():
    states=collections.defaultdict(list)
    for r in csv.DictReader(open(E/'ESKF_STATES.csv')):
        k=r['case']
        if k not in W:continue
        t=float(r['t_s'])
        for l,u in W[k]:
            if l<=t<=l+.5:
                states[k,l].append(r)
    rows=[]
    for k in W:
        events,counts,legacy=load(k);o=O[k];raw=np.load(E/f'{k}_trace0.npz');d=np.load(E/f'{k}_trace1.npz')
        for l,u in W[k]:
            if not states[k,l]:print('missing entry',k,l);continue
            row=min(states[k,l],key=lambda r:float(r['t_s']));start=float(row['t_s'])
            h=raw['h'];sel=np.flatnonzero((h-o>=int(start*1e9))&(h-o<=int(u*1e9)))
            if len(sel)<2:print('missing samples',k,l);continue
            h=h[sel];q=raw['x'][sel];t0=int(h[0]);bg=np.array([float(row['bg_'+a]) for a in 'xyz']);ba=np.array([float(row['ba_'+a]) for a in 'xyz'])
            yaw,pitch,roll=Rotation.from_quat(q[0,3:7]).as_euler('ZYX')
            e=[v for v in events if t0-1000000000<=v[0]<=h[-1]]
            U=np.array([math.cos(yaw),math.sin(yaw)]);N=np.array([-U[1],U[0]])
            def metric(arm,x,c,coverage,imu):
                rel=x-x[0];return dict(case=k,window_start=l,actual_start=(t0-o)*1e-9,end=u,arm=arm,n=len(x),net_lon_m=rel[-1]@U,net_lat_m=rel[-1]@N,lat_ptp_m=np.ptp(rel@N),lat_step_max_mm=np.max(abs(np.diff(rel@N)))*1e3,imu_fresh_fraction=imu,map_axial=c.get('map_axial',0),nhc=c.get('nhc',0),map_reject=c.get('map_reject',0)+c.get('map_physical_reject',0),map_accepted=c.get('map',0)+c.get('map_axial',0)+c.get('map_taper',0),wheel=c.get('wheel',0),opt_y=c.get('opt_y',0),max_gap_ms=np.max(np.diff(h))*1e-6)
            rows.append(metric('FA71_Raw',q[:,:2],{},1.,float('nan')))
            for mode in ['vel','contact','causal_taper']:
                m=RealModel(mode,t0,np.r_[q[0,:2],yaw,q[0,7:9],bg[2]],pitch,roll,bg,ba,legacy=legacy)
                cov=np.load(f'{k}_{l:g}_entry_cov.npz')
                assert int(cov['h'])<=t0 and t0-int(cov['h'])<=50000000
                m.P=cov['P'].copy()
                # Warm only already available raw metadata, not states.
                m.warm_metadata(e)
                j=0
                for j,(et,i,r,v) in enumerate(e):
                    if et>t0:break
                    if legacy and i==11:m.raw_t=et;m.raw_valid=bool(np.isfinite(v[0]) and 0<=v[0]<=409.5);m.wmax=rp.RADIUS*np.max(np.abs(v))
                x=[];imu=[]
                for t in h:
                    while j<len(e) and e[j][0]<=t:
                        et,i,r,v=e[j];j+=1
                        if et>=m.t:m.ingest(et,i,v)
                    m.predict(int(t));x.append(m.x.copy());imu.append(t-m.imu_t<=50000000)
                x=np.array(x);rows.append(metric(mode,x[:,:2],m.count,1.,np.mean(imu)))
                np.savez(f'{k}_{l:g}_{mode}.npz',h=h,x=x)
    with open('REAL_WINDOWS.csv','w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    print('rows',len(rows))
if __name__=='__main__':run()
