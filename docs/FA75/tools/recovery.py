from score import *
r=[];modes=[]
for k in ['sim_closed','fault']:
 o=O[k]
 for label,(h,p,y,v) in {**{n:tracks(k)[n] for n in ['Raw','D','B27']},'FA75Raw':load(k,'C',0),'FA75D':load(k,'C',1)}.items():
  t=(h-o)*1e-9;g=interp(t,ts,gt[:,:2],.15)
  for start in [46.139963,140.59,198.445,253.06,411.44]:
   for horizon in [.1,.5,1,2,5]:
    ix=np.flatnonzero((t>=start)&(t<=start+horizon)&np.isfinite(g).all(1))
    if len(ix)<2 or t[ix[-1]]<start+horizon-.03:continue
    j=ix[-1];e=p[ix]-g[ix];u,n=axis(np.interp(start,ts,gy))
    r.append(dict(case=k,output=label,start=start,horizon_s=horizon,last_s=t[j],
     xy_mm=np.linalg.norm(e[-1])*1000,xy_rms_mm=rms(e)*1000,max_lat_step_mm=abs(np.diff(e@n)).max()*1000,
     estimated_distance_m=np.linalg.norm(p[j]-p[ix[0]]),gt_distance_m=np.linalg.norm(g[j]-g[ix[0]])))
 z=np.genfromtxt(f'{k}_C_mode.csv',delimiter=',',names=True)
 t=(z['t_ns'].astype('i8')-o)*1e-9
 speed=np.linalg.norm(np.gradient(gt[:,:2],ts,axis=0),axis=1)
 active=np.zeros(len(ts),bool)
 for i in range(len(t)):
  end=t[i+1] if i+1<len(t) else 412
  if z['active'][i]:active|=(ts>=t[i])&(ts<end)
 for name,mask in [('active',active),('active_gt_speed_gt_8',active&(speed>8)),('active_creep',active&(speed>=.001)&(speed<.05)),('active_stop',active&(speed<.001))]:
  modes.append(dict(case=k,condition=name,samples=mask.sum(),duration_s=np.sum(np.gradient(ts)[mask]),max_gt_speed=np.max(speed[mask]) if mask.any() else ''))
save('RECOVERY',r);save('MODE_EVALUATION',modes)
