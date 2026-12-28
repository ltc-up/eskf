from score import *
import matplotlib.pyplot as plt
rows=[]; worst=[]
for k in ['sim_closed','fault']:
 o=O[k]; z=np.load(k+'_C_pub1.npz'); h=z['h'];t=(h-o)*1e-9
 g=interp(t,ts,gt[:,:2],.15); yaw=interp(t,ts,np.unwrap(gy),.15)
 normal=np.c_[-np.sin(yaw),np.cos(yaw)]
 vgt=interp(t,ts,np.gradient(gt[:,:2],ts,axis=0),.15)
 low=np.linalg.norm(vgt,axis=1)<=8
 for label,i in [('Raw',0),('D',1)]:
  p=np.load(k+f'_C_pub{i}.npz')
  pos=interp(t,(p['h']-o)*1e-9,p['x'][:,:2])
  e=pos-g; el=(e*normal).sum(1)
  step=np.diff(el)*1000
  ix=np.flatnonzero(low[1:]&low[:-1]&(np.diff(t)<.05)&np.isfinite(step))
  j=ix[abs(step[ix]).argmax()]
  worst.append(dict(case=k,stream=label,t0=t[j],t1=t[j+1],moving_step_mm=step[j],fixed_step_mm=(e[j+1]-e[j])@normal[j]*1000,
   axis_change_mm=e[j+1]@(normal[j+1]-normal[j])*1000,gt_speed=np.linalg.norm(vgt[j]),p99=np.percentile(abs(step[ix]),99),p999=np.percentile(abs(step[ix]),99.9)))
 groups=collections.defaultdict(list)
 for x in csv.DictReader(open(k+'_C_clone.csv')):groups[(float(x['start']),float(x['end']))].append(x)
 for (a,b),group in groups.items():
  x=group[-1];origin=np.array([float(x['origin_online_'+q]) for q in 'xy'])
  g0=interp(np.array([(int(x['anchor_ns'])-o)*1e-9]),ts,gt[:,:2],.15)[0]
  revised=np.array([float(x['origin_revised_'+q]) for q in 'xy'])
  n=np.array([float(x['normal_'+q]) for q in 'xy'])
  rows.append(dict(case=k,start=a,end=b,online_lat_mm=(origin-g0)@n*1000,revised_lat_mm=(revised-g0)@n*1000,
   online_xy_mm=np.linalg.norm(origin-g0)*1000,revised_xy_mm=np.linalg.norm(revised-g0)*1000,
   cross_lat_m2=x['cross_lat'],clone_lat_var_m2=x['P00_lat'],ndt_xy_lat_mm=float(x['C_NDT_XYZ_lat'])*1000,
   ndt_rpy_lat_mm=float(x['C_NDT_RPY_lat'])*1000,nhc_lat_mm=float(x['C_NHC_lat'])*1000))
 fig,ax=plt.subplots(4,1,figsize=(12,9),layout='constrained')
 mode=list(csv.DictReader(open(k+'_C_mode.csv')))
 tm=np.array([(int(x['t_ns'])-o)*1e-9 for x in mode]); active=np.array([int(x['active']) for x in mode])
 a,b=192.72,199.5
 ax[0].step(tm,active,where='post',label='Eligibility');ax[0].set_xlim(a,b)
 lidar=np.load(k+'_C_lidar.npz'); tl=(lidar['t']-o)*1e-9
 ax[1].plot(tl,lidar['v'][:,1]+lidar['v'][:,2],'.-',label='NDT Rxx + Ryy [m²]');ax[1].set_xlim(a,b)
 group=groups[(193.22,198.42)]
 tc=np.array([(int(x['t_ns'])-o)*1e-9 for x in group])
 for key in ['M_lat','C_lat','sigma_relative']:
  ax[2].plot(tc,[float(x[key])*1000 for x in group],label=key+' [mm]')
 for name,z1 in [('FA75',z),('FA74B',np.load('../FA74B_20261228/'+k+'_DIR_pub1.npz'))]:
  ti=(z1['h']-o)*1e-9;g1=interp(ti,ts,gt[:,:2],.15)
  ax[3].plot(ti,(z1['x'][:,:2]-g1)@axis(np.interp(227.95,ts,gy))[1]*1000,label=name+' lateral error [mm]')
 ax[3].set_xlim(227.7,228.4)
 for x in ax:
  x.grid(alpha=.2);x.legend(loc='upper left');x.set_xlabel('Header time [s]')
  x.relim();x.autoscale_view(scalex=False)
 fig.savefig(k+'_diagnostic.png',dpi=145);plt.close(fig)
save('ENTRY_REVISION',rows);save('WORST_STEP',worst)
