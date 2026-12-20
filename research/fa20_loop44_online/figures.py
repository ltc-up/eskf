import numpy as np,csv,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.ndimage import uniform_filter1d
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.grid':True,'grid.alpha':.18,'figure.dpi':150})
def save(name):
 plt.tight_layout();plt.savefig(name+'.png',bbox_inches='tight');plt.close()
modes=['B','C20','C50'];colors=['#364654','#008b85','#cc6821']
def read(f):return list(csv.DictReader(open(f+'.csv')))
rows=read('metrics');wins=json.load(open('windows.json'))
fig,ax=plt.subplots(2,2,figsize=(11,6),sharex=True)
for a,key,title in zip(ax.flat,['p95','xy95_mm','pv100_95_mm','phase_deg'],['20 ms lateral chord P95 (mm)','XY vs B P95 (mm)','100 ms position residual P95 (mm)','1–3 Hz lateral 2nd difference phase (deg)']):
 for mode,c in zip(modes,colors):a.plot([float(r[key]) for r in rows if r['mode']==mode],'.-',label=mode,color=c)
 a.set_title(title);a.set_xlabel('Lap')
ax[0,0].legend(ncol=3)
save('overview')
fig,ax=plt.subplots(2,1,figsize=(11,6))
for m,c in zip(modes,colors):
 x=np.load('lap4.'+m+'.npz');p=x['p'];t=x['time']*1e-9
 if m=='B':
  speed=p[:,6];om=uniform_filter1d(p[:,5],15)
  i=np.argmax(np.where((speed[1:-1]>30)&(abs(om[1:-1])>.08),abs(x['chord']),0))+1
  n=np.arange(i-5,i+6);org=p[i,:2];y=p[i,2];R=np.array([[np.cos(y),-np.sin(y)],[np.sin(y),np.cos(y)]])
 u=(p[n,:2]-org)@R
 ax[0].plot(*u.T,'.-',label=m,color=c)
 ax[1].plot((t[n]-t[i])*1000,u[:,1]*1000,'.-',label=m,color=c)
ax[0].set_aspect('equal',adjustable='datalim');ax[0].set_ylabel('Left (m)');ax[0].set_xlabel('Forward (m)');ax[0].legend(ncol=3)
ax[0].set_title('Loop44 lap 4 · B peak chord in fast turn · lap time %.3f s · equal XY scale'%t[i])
ax[1].set_xlabel('Time relative to peak (ms)');ax[1].set_ylabel('Left (mm)')
save('turn')
d=np.load('kin/A_100ms.npz');t=(d['mid_ns']-wins['lap4'][0])*1e-9
fig,ax=plt.subplots(3,1,figsize=(12,7),sharex=True)
for i in [0,1]:
 for k,c in zip(['base','LIDAR_replay','Ktotal'],colors):
  ax[i].plot(t,d[k][:,i],lw=.7,label=k,color=c,alpha=.85)
 ax[i].set_ylabel(['Longitudinal','Lateral'][i]+' (mm)')
ax[0].legend(ncol=3);ax[0].set_title('Lap 4 · A / 100 ms kinematic balance')
ax[2].plot(t,d['factors'][:,0],color=colors[0]);ax[2].set_ylabel('vx (m/s)');ax[2].set_xlabel('Lap time (s)');ax[2].set_xlim(0,(wins['lap4'][1]-wins['lap4'][0])*1e-9)
save('balance')
d=np.load('epochs_all-usable.npz');t=d['t'];xy=np.linalg.norm(d['B'],axis=1)
idx=np.flatnonzero((np.diff(t)>300000000)|(xy[:-1]<1)|(xy[1:]<1))+1
segments=[a for a in np.split(np.arange(len(t)),idx) if len(a)>=3]
out=open('segments.csv','w');w=csv.writer(out);w.writerow(['lap','start_ns','end_ns','n','speed','B_rmse','C20_rmse','C50_rmse','NDT_rmse','A_rmse'])
for a in sorted(segments,key=lambda a:-len(a)):
 w.writerow([next((k for k,(l,h) in wins.items() if l<=t[a[0]]<h),''),t[a[0]],t[a[-1]],len(a),d['speed'][a].mean(),*[np.mean(np.sum(d[m][a]**2,axis=1))**.5 for m in modes+['NDT','A']]])
out.close()
fig,ax=plt.subplots(2,1,figsize=(11,5),sharex=True)
s=(t-wins['lap0'][0])*1e-9
for m,c in zip(['NDT','B'],['#9370ad',colors[0]]):ax[0].scatter(s,np.linalg.norm(d[m],axis=1),s=2,color=c,label=m)
for m,c in zip(modes[1:],colors[1:]):ax[1].scatter(s,(np.linalg.norm(d[m],axis=1)-xy)*1000,s=2,color=c,label=m)
for a in ax:a.axvspan(*[(u-wins['lap0'][0])/1e9 for u in wins['lap4']],color='grey',alpha=.12);a.legend(ncol=2,markerscale=3)
ax[0].set_ylabel('G1 distance (m)');ax[1].set_ylabel('Change vs B (mm)');ax[1].set_xlabel('Seconds from lap 0 start · shaded lap 4')
save('gps')
