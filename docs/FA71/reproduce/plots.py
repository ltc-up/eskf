import sys,csv,math,collections
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'FA70_20261228'))
from analyze import O,tracks,ts,gt,gy,axis,interp
out=D/'plots';out.mkdir(exist_ok=True)
W=[('sim_closed',76.54,97.54),('fault',193.22,198.42),('l44',155,182.9),('l7',1001,1168),('l44',916,918),('l7',952.627,971.804)]
data=collections.defaultdict(list)
for file,typ in [('ESKF_STATES.csv','state'),('ESKF_PROPAGATION_BUDGET.csv','pred'),('ESKF_UPDATES.csv','upd'),('PRODUCTION_EVENTS.csv','prod'),('NDT_DETAILS.csv','ndt')]:
 for r in csv.DictReader(open(D/file)):
  k=r['case'];t=float(r.get('t_s') or r.get('receive_t_s'));
  if any(k==kk and a-.5<=t<=b+.5 for kk,a,b in W):data[k,typ].append(r)
colors={'D':'#d62728','Raw':'#2070bb','B27':'#8053a5','B15':'#e68613','GT':'#111111','NDT':'#777777'}
for k,a,b in W:
 tr=tracks(k);u,n=axis(float(np.interp(a,(tr['D'][0]-O[k])*1e-9,tr['D'][2])))
 fig,axs=plt.subplots(4,2,figsize=(15,17),constrained_layout=True)
 ax=axs.ravel(); gps=k in ('sim_closed','fault')
 def xyplot(aa,relative=False):
  for name in ['B27','Raw','D']:
   h,p,y,v=tr[name];t=(h-O[k])*1e-9;ix=(t>=a)&(t<=b);p=p[ix]
   if len(p)<2:continue
   q=(p-p[0])@np.column_stack([u,n]) if relative else p
   aa.plot(q[:,0],q[:,1],label=name,color=colors[name],lw=1.2)
  if gps:
   ix=(ts>=a)&(ts<=b);p=gt[ix,:2]
   if len(p)>1:
    q=(p-p[0])@np.column_stack([u,n]) if relative else p
    aa.plot(q[:,0],q[:,1],label='GT',color=colors['GT'],lw=1.5)
  aa.set_aspect('equal',adjustable='datalim');aa.legend(fontsize=8);aa.grid(True)
 xyplot(ax[0]);ax[0].set_title('01 Rear axle map XY · m')
 xyplot(ax[1],True);ax[1].set_title('02 Entry-aligned longitudinal / lateral · m')
 for name in ['Raw','D','B27']:
  h,p,y,v=tr[name];t=(h-O[k])*1e-9;ix=(t>=a)&(t<=b);q=p[ix]
  if gps:
   g=interp(t[ix],ts,gt[:,:2],.15);e=(q-g)@n
  else:e=(q-q[0])@n
  ax[2].plot(t[ix],e*1000,label=name,color=colors[name],lw=1)
 nd=[r for r in data[k,'ndt'] if r['model']=='ESKF' and a<=float(r['measurement_t_s'])<=b]
 if gps and nd:ax[2].plot([float(r['measurement_t_s']) for r in nd],[float(r['ndt_lat_error_m'])*1000 for r in nd],label='NDT−GT (vehicle lateral)',color='#777777',lw=.8)
 ax[2].set_title('03 Lateral '+('error / NDT reference' if gps else 'relative displacement')+' · mm')
 st=[r for r in data[k,'state'] if a<=float(r['t_s'])<=b]
 ax[3].plot([float(r['t_s']) for r in st],[math.sqrt(max(0,float(r['lat_var'])))*1000 for r in st],label='ESKF')
 pr=[r for r in data[k,'prod'] if a<=float(r['t_s'])<=b and (r['kind']=='PROD_PRED' or r['accepted']=='1')]
 ax[3].plot([float(r['t_s']) for r in pr],[math.sqrt(max(0,float(r['var1'])))*1000 for r in pr],label='B27',color=colors['B27'])
 ax[3].set_title('04 Fixed-entry lateral σ · mm')
 for typ,src,col in [('pred','IMU','#2070bb'),('upd','NHC','#e68613'),('upd','LIDAR','#d62728'),('upd','WHEEL','#8053a5'),('upd','KISTLER','#2ca02c')]:
  rr=[r for r in data[k,typ] if a<=float(r['t_s'])<=b and (typ=='pred' or (r['source']==src and r['accepted']=='1'))]
  if rr:
   t=np.array([float(r['t_s']) for r in rr]);v=np.array([float(r['rear_lat_delta_m']) for r in rr]);bins=collections.defaultdict(float)
   for ti,vi in zip(t,v):bins[round(ti*10)/10]+=vi
   tt=sorted(bins);ax[4].plot(tt,np.cumsum([bins[x] for x in tt])*1000,label=src,color=col)
 ax[4].set_title('05 Signed cumulative rear lateral steps · mm')
 for field,label in [('prior_lat_innovation_m','innovation · mm'),('lat_correction_m','correction · mm')]:
  ax[5].plot([float(r['measurement_t_s']) for r in nd],[float(r[field])*1000 for r in nd],label=label)
 ax[5].set_title('06 ESKF NDT update · mm')
 ax[6].plot([float(r['measurement_t_s']) for r in nd],[float(r['lat_gain']) for r in nd],label='ESKF')
 nb=[r for r in data[k,'ndt'] if r['model']=='B27' and a<=float(r['measurement_t_s'])<=b]
 ax[6].plot([float(r['measurement_t_s']) for r in nb],[float(r['lat_gain']) for r in nb],label='B27 substep',alpha=.7)
 ax[6].set_title('07 Effective lateral gain · per update')
 for c in ['roll','pitch']:
  ax[7].plot([float(r['t_s']) for r in st],np.rad2deg([float(r[c]) for r in st]),label=c)
 ax[7].set_title('08 Attitude · degrees')
 for aa in ax[2:]:
  aa.set_xlabel('physical time relative to bag origin · s');aa.grid(True);aa.legend(fontsize=8)
 fig.suptitle(f'FA71 {k} {a}–{b} s | fixed rear-axis projection',fontsize=15)
 fig.savefig(out/f'{k}_{a:g}_{b:g}.png',dpi=135);plt.close(fig)
