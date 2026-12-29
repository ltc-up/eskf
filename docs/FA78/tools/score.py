"""Physical Header scoring only; no GT access from estimator scripts."""
import numpy as np, pathlib, struct, csv, math, sys, collections, json
from scipy.spatial.transform import Rotation
ROOT=pathlib.Path(__file__).resolve().parent.parent
REF=ROOT/'FA75_delivery';O=1798110232532066000
gt=np.genfromtxt(ROOT/'FA52_20261225/sim_closed/gt.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
gt_t=(gt['header_ns']-O)*1e-9
rot=Rotation.from_euler('z',90,degrees=True)*Rotation.from_quat(np.column_stack([gt[k] for k in ('qx','qy','qz','qw')]))
g=np.column_stack([gt['y'],gt['x'],-gt['z']])-rot.apply([1.5,0,.31])
gy=np.unwrap(rot.as_euler('ZYX')[:,0])
gv=np.gradient(g[:,:2],gt_t,axis=0);gspeed=np.linalg.norm(gv,axis=1);gacc=np.gradient(gspeed,gt_t);gyr=np.gradient(gy,gt_t)
W=[(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(335.745,342),(378.47,411.44)]
# Strict stop cores: independently selected by FA76/FA75 and GT speed for scoring only.
Wstop=[(78,97),(123,140.59),(193.22,198.42),(229.15,253.06),(378.47,411.44)]
def interp(t,th,xy):
    return np.column_stack([np.interp(t,th,v) for v in xy.T])
def historical(h,h0,xy,max_gap=.05):
    t=(h-O)*1e-9;t0=(h0-O)*1e-9;j=np.searchsorted(h0,h)
    idx=np.clip(j,1,len(h0)-1)
    a=interp(t,t0,xy)
    eq=(j<len(h0))&(h0[np.minimum(j,len(h0)-1)]==h)
    valid=eq|((h>=h0[0])&(h<=h0[-1])&(np.diff(h0)[idx-1]<=max_gap*1e9))
    return np.where(valid[:,None],a,np.nan)
def tracker(h,p,v,yaw):
    out=np.full_like(p,np.nan);out[0]=p[0];lastv=v[0];inte=np.zeros(2);fail=''
    for i in range(1,len(h)):
        dt=(h[i]-h[i-1])*1e-9
        if not 0<dt<=.05:fail='Gap';break
        pred=out[i-1]+.5*dt*(lastv+v[i]);err=p[i]-pred;nxt=inte+dt*err
        U=np.array([np.cos(yaw[i]),np.sin(yaw[i])]);N=np.array([-U[1],U[0]])
        a=min(1.,dt/.025);b=min(1.,dt*np.hypot(1/.12,np.linalg.norm(v[i])/1.5))
        cor=U*(a*(U@err)+.1*a*a/dt*(U@nxt))+N*(b*(N@err)+.1*b*b/dt*(N@nxt))
        if not np.isfinite(cor).all() or np.linalg.norm(err-cor)>.30:fail='Excess';break
        out[i]=pred+cor;inte=nxt;lastv=v[i]
    return out,fail
from functools import lru_cache
@lru_cache(None)
def dropout_windows():
    F=struct.Struct('<qqii10d')
    def headers(path):return {h for h,r,i,f,*v in F.iter_unpack(pathlib.Path(path).read_bytes()) if i==2}
    hs=np.array(sorted(headers('sim_closed_base_ideal.bin')-headers('sim_closed_dropout_ideal.bin')),dtype='i8')
    return [((a[0]-O)*1e-9,(a[-1]-O)*1e-9) for a in np.split(hs,np.flatnonzero(np.diff(hs)>100_000_000)+1) if len(a)]
def scores(stem,arm,layer,h,p,v=None,fail=''):
    t=(h-O)*1e-9;truth=interp(t,gt_t,g[:,:2]);theta=np.interp(t,gt_t,gy);speed=np.interp(t,gt_t,gspeed);acc=np.interp(t,gt_t,gacc);yr=np.interp(t,gt_t,gyr)
    U=np.column_stack([np.cos(theta),np.sin(theta)]);N=np.column_stack([-np.sin(theta),np.cos(theta)])
    e=p-truth;lat=np.sum(e*N,axis=1);lon=np.sum(e*U,axis=1);good=np.isfinite(p).all(axis=1)
    refv=interp(t,gt_t,gv);ve=None if v is None else v-refv
    groups=[('all',np.ones(len(t),bool)),('low',speed<=8),('mid',(speed>8)&(speed<25)),('high',speed>=25),('braking',(acc<-2)&(speed>1)),('cornering',(abs(yr)>.12)&(speed>8))]
    groups.extend((f'{l:g}-{u:g}',(t>=l)&(t<=u)) for l,u in W)
    if stem.startswith('sim_closed'):
        # Locate actual injected dropout intervals by physical inventory difference.
        from functools import lru_cache
        for k,(l,u) in enumerate(dropout_windows()):
            groups.append((f'dropout{k+1}',(t>=l)&(t<=u)))
            groups.append((f'dropout{k+1}_recovery',(t>u)&(t<=u+1.)))
    rows=[]
    for group,mask in groups:
        m=mask&good;n=m.sum();adj=m[:-1]&m[1:]&(np.diff(h)<=50_000_000)
        slat=lat
        if '-' in group and n:
            theta0=theta[np.flatnonzero(mask)[0]]
            slat=e@np.array([-np.sin(theta0),np.cos(theta0)])
        st=abs(np.diff(slat))[adj]
        row=dict(case=stem,arm=arm,layer=layer,window=group,n=n,total=int(mask.sum()),coverage=n/max(1,mask.sum()),failure=fail,
            xy_rms_mm=np.sqrt(np.mean(np.sum(e[m]**2,axis=1)))*1000 if n else np.nan,
            lat_rms_mm=np.sqrt(np.mean(slat[m]**2))*1000 if n else np.nan,
            lon_rms_mm=np.sqrt(np.mean(lon[m]**2))*1000 if n else np.nan,
            lat_ptp_mm=np.ptp(slat[m])*1000 if n else np.nan,
            lat_step_mm=max(st)*1000 if len(st) else np.nan,
            lat_step_p99_mm=np.quantile(st,.99)*1000 if len(st) else np.nan,
            net_lat_mm=(slat[m][-1]-slat[m][0])*1000 if n else np.nan,
            vy_rms_mps=np.sqrt(np.mean(np.sum(ve[m]*N[m],axis=1)**2)) if n and ve is not None else np.nan)
        if n:
            ix=np.flatnonzero(m);u=U[ix[0]];nn=N[ix[0]]
            dp=p[ix[-1]]-p[ix[0]];dg=truth[ix[-1]]-truth[ix[0]]
            row.update(net_lon_mm=dp@u*1000,gt_net_lon_mm=dg@u*1000,gt_net_lat_mm=dg@nn*1000,pos_net_lat_mm=dp@nn*1000)
        if n and len(st):row['worst_step_s']=t[1:][adj][np.argmax(st)]
        rows.append(row)
    return rows
def run():
    allrows=[];curves={}
    for case in ['sim_closed','fault']:
        for timing in ['ideal','arrival']:
            for variant in (['base','dropout','noise_delay'] if case=='sim_closed' else ['base']):
                stem=f'{case}_{variant}_{timing}';grid=pathlib.Path(stem+'_grid.bin')
                h=np.fromfile(grid,dtype='<i8').reshape(-1,2)[:,0]
                curves[stem]={}
                for arm in ['A','B','C','D','native','D_no_vy','D_no_tilt']:
                    path=pathlib.Path(stem+'_'+arm+'.csv')
                    if not path.exists():continue
                    z=np.genfromtxt(path,delimiter=',',names=True,dtype=[('h','i8'),('r','i8')]+[(k,'f8') for k in 'x y z yaw pitch roll vx vy vz world_vx world_vy bgz sigma_x sigma_y'.split()])
                    if len(z)!=len(h):print('coverage',path,len(z),len(h));continue
                    assert np.array_equal(h,z['h']),path
                    p=np.column_stack([z['x'],z['y']]);v=np.column_stack([z['world_vx'],z['world_vy']])
                    d,fail=tracker(h,p,v,z['yaw'])
                    allrows.extend(scores(stem,arm,'Raw',h,p,v))
                    allrows.extend(scores(stem,arm,'Dcommon',h,d,v,fail))
                    curves[stem][arm+'_Raw']=p;curves[stem][arm+'_Dcommon']=d
                if variant=='base':
                    for arm,ix in [('FA75_Raw',0),('FA75_D',1)]:
                        z=np.load(REF/f'{case}_C_pub{ix}.npz')
                        p=historical(h,z['h'],z['x'][:,:2])
                        allrows.extend(scores(stem,arm,'historical',h,p))
                        curves[stem][arm]=p
                    z=np.loadtxt(ROOT/f'FA68_20261227/extended/{case}.states',delimiter=',',usecols=(0,1,2),dtype=[('h','i8'),('x','f8'),('y','f8')])
                    p=historical(h,z['h'],np.column_stack([z['x'],z['y']]))
                    allrows.extend(scores(stem,'B27','historical',h,p));curves[stem]['B27']=p
                    curves[stem]['GT']=interp((h-O)*1e-9,gt_t,g[:,:2])
    with open('METRICS.csv','w') as f:
        writer=csv.DictWriter(f,fieldnames=sorted(set().union(*(row.keys() for row in allrows))));writer.writeheader();writer.writerows(allrows)
    if '--export' not in sys.argv:return
    from mcap.reader import make_reader
    from mcap.writer import Writer
    import xml.etree.ElementTree as E
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for case in ['sim_closed','fault']:
        stem=case+'_base_arrival';h=np.fromfile(stem+'_grid.bin',dtype='<i8').reshape(-1,2)[:,0];t=(h-O)*1e-9
        cv=curves[stem]
        with open(REF/f'FA75_{case}.mcap','rb') as f:schema=next(v for v in make_reader(f).get_summary().schemas.values() if v.name=='geometry_msgs/msg/PointStamped')
        filename=f'FA78_{case}.mcap'
        with open(filename,'wb') as f:
            w=Writer(f);w.start(profile='ros2',library='FA78 common input diagnostic')
            sid=w.register_schema(name=schema.name,encoding=schema.encoding,data=schema.data)
            ids={n:w.register_channel(topic=f'/fa78/{n}/xy',message_encoding='cdr',schema_id=sid) for n in cv}
            for i,tt in enumerate(h):
                sec,ns=divmod(int(tt),10**9)
                for name,p in cv.items():
                    if not np.isfinite(p[i]).all():continue
                    data=struct.pack('<4siII4s3d',b'\x00\x01\x00\x00',sec,ns,4,b'map\x00',p[i,0],p[i,1],0.)
                    w.add_message(channel_id=ids[name],log_time=int(tt),publish_time=int(tt),data=data)
            w.finish()
        with open(filename,'rb') as f:
            counts=collections.Counter(ch.topic for _,ch,msg in make_reader(f,validate_crcs=True).iter_messages())
            for name,p in cv.items():assert counts[f'/fa78/{name}/xy']==np.isfinite(p).all(axis=1).sum()
        print(filename,'verified',sum(counts.values()))
        fig,axs=plt.subplots(2,3,figsize=(15,8))
        for ax,(l,u) in zip(axs.ravel(),[W[i] for i in (0,1,3,4,5,7)]):
            ix=(t>=l)&(t<=u);th=np.interp(l,gt_t,gy);U=np.array([np.cos(th),np.sin(th)]);N=np.array([-U[1],U[0]])
            for name in ['GT','B27','FA75_D','A_Dcommon','B_Dcommon','C_Dcommon','D_Dcommon']:
                if name not in cv:continue
                q=cv[name][ix];p=q-q[0];ax.plot(p@U*1000,p@N*1000,label=name,lw=.9)
            ax.set_title(f'{l}-{u} s');ax.set_xlabel('longitudinal mm');ax.set_ylabel('lateral mm');ax.grid(alpha=.2)
        axs[0,0].legend(fontsize=7);fig.tight_layout();fig.savefig(case+'_focus.png',dpi=150);plt.close(fig)
    root=E.Element('root',version='3.0');tabs=E.SubElement(root,'tabbed_widget',name='Main Window',parent='main_window')
    for tabname,names in [('后轴XY · Raw',['GT','B27','FA75_Raw','A_Raw','B_Raw','C_Raw','D_Raw']),('后轴XY · Dcommon',['GT','B27','FA75_D','A_Dcommon','B_Dcommon','C_Dcommon','D_Dcommon'])]:
        tab=E.SubElement(tabs,'Tab',containers='1',tab_name=tabname);cn=E.SubElement(tab,'Container');sp=E.SubElement(cn,'DockSplitter',orientation='|',count='1',sizes='1.0');area=E.SubElement(sp,'DockArea',name=tabname);plot=E.SubElement(area,'plot',mode='XYPlot',style='Lines',line_width='1.5')
        for name,color in zip(names,['#171717','#8044ba','#de7b0e','#2467bf','#009fae','#138549','#ed425b']):
            E.SubElement(plot,'curve',name=name,color=color,curve_x=f'/fa78/{name}/xy/point/x',curve_y=f'/fa78/{name}/xy/point/y')
    E.ElementTree(root).write('FA78.xml',encoding='utf-8',xml_declaration=True)
if __name__=='__main__':run()
