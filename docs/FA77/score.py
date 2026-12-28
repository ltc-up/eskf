import csv,sys,struct,collections,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
from mcap.reader import make_reader
from mcap.writer import Writer
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from replay_radar import ROOT,O,FA76
from real_windows import E
W=[('initial',5,50),('early',66,78),('predeparture',78,149),('reverse',151.75,154.75),('middle',155,182.9),('launch',182.9,190),('running',190,205)]
ARMS=['off','radar_map','radar_taper','radar_hold','radar_hold250','radar_holdmean']
def save(f,rows):
    with open(f,'w',newline='') as s:
        w=csv.DictWriter(s,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def read_csv(p):
    return list(csv.DictReader(open(p)))
def interp(h,hs,x):
    # Integer epochs are subtracted before float conversion.
    tt=(h-O)*1e-9;t=(hs-O)*1e-9
    a=np.column_stack([np.interp(tt,t,v) for v in x.T]);j=np.searchsorted(hs,h).clip(1,len(hs)-1)
    ok=(h>=hs[0])&(h<=hs[-1])&((hs[j]-hs[j-1])<50_000_000)
    a[~ok]=np.nan;return a
def original(p):
    q=read_csv(p);h=np.array([int(r['header_ns']) for r in q],dtype='i8')
    x=np.array([[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw','vx','vy','vz')] for r in q]);return h,x
base=np.load(E/'l44_trace0.npz');bt=(base['h']-O)*1e-9
bq=Rotation.from_quat(base['x'][:,3:7]).as_euler('ZYX');by=np.unwrap(bq[:,0])
def axis(l):
    a=np.interp(l,bt,by);return np.array([np.cos(a),np.sin(a)]),np.array([-np.sin(a),np.cos(a)])
prod=original(ROOT/'FA33.8LskpJnZ/shared/production_0.csv')
old=original(ROOT/'FA34.Y6Jr2mGU/shared/live_csv/radar_odom.csv')
d=np.load(E/'l44_trace1.npz')
scan=read_csv(ROOT/'FA24.2OG5BEu7/stationary_followup_20261222/relative_scan.csv')
r0=read_csv('RADAR_INPUT.csv');rt=np.array([int(r['header_ns']) for r in r0],dtype='i8')
rv=np.array([[float(r['vx']),float(r['vy'])] for r in r0])
# GPS1 historical engineering reference only; use validated 75 ms evaluation
# alignment from original FA33, not an estimator input/new calibration.
gps=np.genfromtxt(ROOT/'fa16_loop44_1224/gps44.csv',delimiter=',',names=True)
raw=np.load(ROOT/'fa16_loop44_1224/vectornav_raw.npz')
ns=np.rint(raw['gps1__timestamp']*1e9).astype('i8')-75_000_000
ep=np.load(next(ROOT.glob('*QSk54OuK/epochs.npz')));assert np.array_equal(ns,ep['ns'])
gn=np.rint(gps['timestamp']*1e9).astype('i8');j=np.searchsorted(gn,ns).clip(1,len(gn)-1);j-=abs(gn[j-1]-ns)<abs(gn[j]-ns)
ant=np.column_stack([gps['ant1_enu_'+a][j] for a in 'xyz'])
ref_mask=ep['g1_full']&(ns>=O)&(ns<O+205_000_000_000);nh=ns[ref_mask];ant=ant[ref_mask]
rows=[];relrows=[];gpsrows=[];bud=[];allcurves={}
for tag in ('66','start'):
    z=np.load(f'{tag}_off.npz');h=z['h'];t=(h-O)*1e-9
    curves={};states={};yy={}
    for name,file in [('FA71_Raw',base),('FA71_D',d)]:
        curves[name]=interp(h,file['h'],file['x'][:,:2])
        yy[name]=np.interp(t,(file['h']-O)*1e-9,np.unwrap(Rotation.from_quat(file['x'][:,3:7]).as_euler('ZYX')[:,0]))
    for name,(hh,xx) in [('Production',prod),('FA34_Radar',old)]:
        curves[name]=interp(h,hh,xx[:,:2])
        yy[name]=np.interp(t,(hh-O)*1e-9,np.unwrap(Rotation.from_quat(xx[:,3:7]).as_euler('ZYX')[:,0]))
    for mode in ARMS:
        z=np.load(f'{tag}_{mode}.npz');assert np.array_equal(h,z['h']);states[mode]=z['x']
        curves[mode]=z['x'][:,:2];yy[mode]=np.unwrap(z['x'][:,2])
    for arm,p in curves.items():
        for w,l,u in W:
            m=(t>=l)&(t<u)&np.isfinite(p).all(1)
            if m.sum()<2:continue
            U,N=axis(l);x=p[m];lat=x@N;lon=x@U;dt=np.diff(t[m]);dlat=np.diff(lat);vv=states.get(arm)
            # At driving times fixed-axis PTP includes real curvature and is not drift.
            rows.append(dict(entry=tag,arm=arm,window=w,start=l,end=u,n=int(m.sum()),lat_ptp_mm=np.ptp(lat)*1000,lat_step_max_mm=np.max(abs(dlat[dt<.05]))*1000,lat_net_mm=(lat[-1]-lat[0])*1000,lon_net_m=lon[-1]-lon[0],vy_rms_mmps=np.sqrt(np.mean(vv[m,4]**2))*1000 if vv is not None else '',radar_fresh_frac=vv[m,18].mean() if vv is not None else '',axial_qualification_frac=vv[m,20].mean() if vv is not None else ''))
            if vv is not None:
                a,b=vv[m][[0,-1]];prop=b[12:14]-a[12:14];fix=b[14:16]-a[14:16]
                bud.append(dict(entry=tag,arm=arm,window=w,prop_lat_mm=prop@N*1000,update_lat_mm=fix@N*1000,total_lat_mm=(x[-1]-x[0])@N*1000,closure_mm=np.linalg.norm((x[-1]-x[0])-prop-fix)*1000))
            err=[]
            for s in scan:
                if s['window']!=w:continue
                a=float(s['anchor']);b=float(s['time'])
                if not(t[0]<=a<=b<=t[-1]):continue
                p0=interp(np.array([O+round(a*1e9),O+round(b*1e9)],dtype='i8'),h,p)
                if not np.isfinite(p0).all():continue
                # Horizontal y-axis proxy: independent scan dy includes tiny tilt/z
                # components; no proxy state z is reconstructed.
                _,n0=axis(a);err.append((p0[1]-p0[0])@n0-float(s['dy']))
            if err:relrows.append(dict(entry=tag,arm=arm,window=w,matched_pairs=len(err),relative_lidar_lat_rmse_mm=np.sqrt(np.mean(np.asarray(err)**2))*1000))
            ix=(nh>=O+round(l*1e9))&(nh<O+round(u*1e9));th=nh[ix]
            if len(th):
                xy=interp(th,h,p);q=(th-O)*1e-9
                # Common historical native tilt only for score, yaw from each arm.
                ypr=np.column_stack([np.interp(q,t,yy[arm]),np.interp(q,bt,bq[:,1]),np.interp(q,bt,bq[:,2])])
                z=xy+Rotation.from_euler('ZYX',ypr).apply([3.247,0,.583])[:,:2]-ant[ix,:2]
                ok=np.isfinite(z).all(1)
                if ok.any():gpsrows.append(dict(entry=tag,arm=arm,window=w,n=int(ok.sum()),gps1_proxy_xy_rmse_mm=np.sqrt(np.mean(np.sum(z[ok]**2,axis=1)))*1000,gps1_proxy_lat_rmse_mm=np.sqrt(np.mean((z[ok]@N)**2))*1000))
    allcurves[tag]=(h,curves,states)
    fig,axes=plt.subplots(2,3,figsize=(14,8))
    for ax,(w,l,u) in zip(axes.ravel(),W[:6]):
        m=(t>=l)&(t<u);U,N=axis(l)
        if m.sum()<2:continue
        for name in ['Production','FA71_D','off','radar_map','radar_taper','radar_hold250','radar_holdmean']:
            q=curves[name][m];q=q-q[0];ax.plot(q@U*1000,q@N*1000,label=name,lw=1)
        ax.set_title(f'{w}: {l:g}-{u:g}s');ax.set_xlabel('longitudinal mm');ax.set_ylabel('lateral mm');ax.grid(alpha=.2)
    axes[0,1].legend(fontsize=7);fig.tight_layout();fig.savefig(tag+'_entry_aligned.png',dpi=160);plt.close(fig)
save('METRICS.csv',rows);save('LIDAR_RELATIVE.csv',relrows);save('GPS1_PROXY.csv',gpsrows);save('BUDGET.csv',bud)
with open(FA76/'FA76_sim_closed.mcap','rb') as f:
    R=make_reader(f).get_summary();schema=next(v for v in R.schemas.values() if v.name=='geometry_msgs/msg/PointStamped')
for tag,(h,curves,states) in allcurves.items():
    f=f'FA77_{tag}.mcap'
    with open(f,'wb') as out:
        w=Writer(out);w.start(profile='ros2',library='FA77 Header replay diagnostic')
        sc=w.register_schema(name=schema.name,encoding=schema.encoding,data=schema.data)
        ids={name:w.register_channel(topic=f'/fa77/{name}/xy',message_encoding='cdr',schema_id=sc) for name in curves}
        vxids={name:w.register_channel(topic=f'/fa77/{name}/velocity',message_encoding='cdr',schema_id=sc) for name in states}
        rid=w.register_channel(topic='/fa77/radar_measurement/velocity',message_encoding='cdr',schema_id=sc)
        def emit(id,tt,a):
            sec,ns=divmod(int(tt),10**9);data=struct.pack('<4siII4s3d',b'\x00\x01\x00\x00',sec,ns,4,b'map\x00',a[0],a[1],0.)
            if np.isfinite(a).all():w.add_message(channel_id=id,log_time=int(tt),publish_time=int(tt),data=data)
        j=np.searchsorted(rt,h[0])
        for ix,tt in enumerate(h):
            while j<len(rt) and rt[j]<=tt:emit(rid,rt[j],rv[j]);j+=1
            for n,p in curves.items():emit(ids[n],tt,p[ix])
            for n,p in states.items():emit(vxids[n],tt,p[ix,3:5])
        w.finish()
    with open(f,'rb') as inp:
        ct=collections.Counter(ch.topic for _,ch,msg in make_reader(inp,validate_crcs=True).iter_messages())
        assert len(ct)==len(ids)+len(vxids)+1
        print(f,'verified',sum(ct.values()),'topics',len(ct))
