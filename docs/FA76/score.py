"""GT used ONLY here; native physical Header window scoring and comparison MCAP."""
import pathlib, csv, struct, collections, math
import numpy as np
from scipy.spatial.transform import Rotation
from mcap.reader import make_reader
from mcap.writer import Writer
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from replay import ROOT, REF, O, load_raw
MODES=['vel','hybrid','colored','sep_vel','sep_hybrid','axial','nomap','contact','axial_contact','causal_axial','causal_taper']
W=[(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(378.47,411.44)]
a=np.genfromtxt(ROOT/'FA52_20261225/sim_closed/gt.csv',names=True,delimiter=',',dtype=None,encoding='utf8')
gt_t=(a['header_ns']-O)*1e-9
rot=Rotation.from_euler('z',90,degrees=True)*Rotation.from_quat(np.column_stack([a[k] for k in ['qx','qy','qz','qw']]))
gt=np.stack([a['y'],a['x'],-a['z']],1)-rot.apply([1.5,0,.31]);yaw=np.unwrap(rot.as_euler('ZYX')[:,0])
gt_speed=np.linalg.norm(np.gradient(gt[:,:2],gt_t,axis=0),axis=1)
def rms(x):return np.sqrt(np.mean(np.sum(x*x,axis=-1)))
def interp(t,ht,x):
    return np.array([np.interp(t,ht,xx) for xx in x.T]).T
def axis(l):
    a=np.interp(l,gt_t,yaw);return np.array([np.cos(a),np.sin(a)]),np.array([-np.sin(a),np.cos(a)])
def save(path,rows):
    with open(path,'w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def get_prod(k,t):
    a=np.loadtxt(ROOT/'FA68_20261227/extended'/f'{k}.states',delimiter=',',usecols=(1,2))
    with open(ROOT/'FA68_20261227/extended'/f'{k}.states') as f:
        h=np.array([int(line.split(',')[0]) for line in f],dtype='i8')
    return interp(t,(h-O)*1e-9,a)
rows=[];budget=[];corr=[]
for k in ['sim_closed','fault']:
    r=np.load(REF/f'{k}_C_pub0.npz');h=r['h'];t=(h-O)*1e-9
    ref=interp(t,gt_t,gt[:,:2]);speed=np.interp(t,gt_t,gt_speed)
    prod=get_prod(k,t)
    d=np.load(REF/f'{k}_C_pub1.npz');old=interp(t,(d['h']-O)*1e-9,d['x'][:,:2])
    curves={'GT':ref,'FA75_Raw':r['x'][:,:2],'FA75_D':old,'B27':prod}
    for mode in MODES:
        z=np.load(f'{k}_{mode}.npz');assert np.array_equal(h,z['h']);curves[mode]=z['x'][:,:2]
    for mode,q in curves.items():
        e=q-ref
        for group,mask in [('all',np.ones(len(t),bool)),('fast',speed>=25),('low',speed<=8)]:
            theta=np.interp(t,gt_t,yaw);normal=np.c_[-np.sin(theta),np.cos(theta)];lat=np.sum(e*normal,axis=1)
            adj=mask[1:]&mask[:-1]&(np.diff(t)<.05)
            rows.append(dict(case=k,arm=mode,window=group,start='',end='',n=int(mask.sum()),xy_rms_mm=rms(e[mask])*1e3,lat_ptp_mm='',lat_step_mm=np.max(abs(np.diff(lat)[adj]))*1e3,net_lon_mm='',net_lat_mm='',gt_lon_mm=''))
        for l,u in W:
            m=(t>=l)&(t<=u);U,N=axis(l);v=q[m]-q[m][0];lat=e[m]@N
            rows.append(dict(case=k,arm=mode,window='focus',start=l,end=u,n=int(m.sum()),xy_rms_mm=rms(e[m])*1e3,lat_ptp_mm=np.ptp(lat)*1e3,lat_step_mm=abs(np.diff(lat)).max()*1e3,net_lon_mm=v[-1]@U*1e3,net_lat_mm=v[-1]@N*1e3,gt_lon_mm=(ref[m][-1]-ref[m][0])@U*1e3))
            if mode in MODES:
                z=np.load(f'{k}_{mode}.npz')['x'][m];a0=z[0];a1=z[-1]
                budget.append(dict(case=k,arm=mode,start=l,end=u,prop_lon_mm=(a1[12:14]-a0[12:14])@U*1e3,prop_lat_mm=(a1[12:14]-a0[12:14])@N*1e3,update_lon_mm=(a1[14:16]-a0[14:16])@U*1e3,update_lat_mm=(a1[14:16]-a0[14:16])@N*1e3,vy_rms_mps=np.sqrt(np.mean(z[:,4]**2)),fresh_vy_fraction=z[:,18].mean(),closure_mm=np.linalg.norm((a1[:2]-a0[:2])-(a1[12:16]-a0[12:16]).reshape(2,2).sum(0))*1e3))
    # NDT correlation against actual recorded GT; no calibration parameters derived from GT.
    events,_=load_raw(k);nd=np.array([[(tt-O)*1e-9,*vv[:2]] for tt,i,rr,vv in events if i==7])
    for l,u in [(10,40),*W]:
        ix=(nd[:,0]>=l)&(nd[:,0]<=u);z=nd[ix]
        if len(z)<4:continue
        U,N=axis(l);e=z[:,1:]-interp(z[:,0],gt_t,gt[:,:2]);e=e@N
        centered=e-e.mean()
        ac=lambda d:float(centered[d:]@centered[:-d]/(centered@centered)) if len(e)>d else float('nan')
        corr.append(dict(case=k,start=l,end=u,n=len(e),mean_lat_mm=e.mean()*1e3,std_lat_mm=e.std()*1e3,rho1=ac(1),rho5=ac(5),rho10=ac(10)))
    fig,axs=plt.subplots(2,3,figsize=(14,8))
    for ax,(l,u) in zip(axs.ravel(),[W[i] for i in (0,1,2,3,5,6)]):
        m=(t>=l)&(t<=u);U,N=axis(l)
        for mode,q in curves.items():
            if mode in ('FA75_Raw','colored'):continue
            z=q[m]-q[m][0];ax.plot(z@U*1e3,z@N*1e3,label=mode,lw=1)
        ax.set_title(f'{l} - {u} s');ax.set_xlabel('longitudinal mm');ax.set_ylabel('lateral mm');ax.grid(alpha=.2)
    axs[0,0].legend(fontsize=7);fig.tight_layout();fig.savefig(f'{k}_entry_aligned.png',dpi=160);plt.close(fig)
    # Compact diagnostic MCAP, physical Header also used as log time.
    with open(REF/f'FA75_{k}.mcap','rb') as f:
        s=make_reader(f).get_summary()
        schema=next(v for v in s.schemas.values() if v.name=='geometry_msgs/msg/PointStamped')
    with open(f'FA76_{k}.mcap','wb') as f:
        w=Writer(f);w.start(profile='ros2',library='FA76 frozen diagnostic')
        sid=w.register_schema(name=schema.name,encoding=schema.encoding,data=schema.data)
        ids={n:w.register_channel(topic=f'/fa76/{n}/xy',message_encoding='cdr',schema_id=sid) for n in curves}
        for ix,tt in enumerate(h):
            sec,ns=divmod(int(tt),10**9)
            for name,q in curves.items():
                data=struct.pack('<4siII4s3d',b'\x00\x01\x00\x00',sec,ns,4,b'map\x00',q[ix,0],q[ix,1],0.)
                w.add_message(channel_id=ids[name],log_time=int(tt),publish_time=int(tt),data=data)
        w.finish()
    with open(f'FA76_{k}.mcap','rb') as f:
        m=make_reader(f,validate_crcs=True)
        ct=collections.Counter(ch.topic for _,ch,msg in m.iter_messages());assert all(v==len(h) for v in ct.values()) and len(ct)==len(curves)
        print(k,'MCAP verified',sum(ct.values()),len(ct),flush=True)
save('METRICS.csv',rows);save('BUDGET.csv',budget);save('NDT_CORRELATION.csv',corr)
