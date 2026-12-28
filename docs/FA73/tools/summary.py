from score import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(3,2,figsize=(12,10),layout='constrained')
focus=[('sim_closed',76.54,97.54,'SIM  /  platform'),('fault',193.22,198.42,'SIM  /  Kistler fault'),('l44',155,182.9,'Loop44  /  middle stop'),('l7',1001,1168,'Loop7  /  long stop')]
for ax,(k,a,b,title) in zip(axes.flat,focus):
 tr=alltracks(k);o=O[k];h,p,y,v=tr['D']
 n=axis(np.interp(a,(h-o)*1e-9,y) if k.startswith('l') else np.interp(a,ts,gy))[1]
 for name,col,label in [('D','#c03945','D'),('B27','#7547ae','B27'),('holdD','#008c91','Park D')]:
  h,p,y,v=tr[name];t=(h-o)*1e-9;m=(t>=a)&(t<=b);lat=(p[m]-p[m][0])@n*1e3
  ax.plot(t[m]-a,lat,color=col,lw=2,label=label)
 ax.set_title(title+'     '+str(a)+' – '+str(b)+' s',loc='left')
 ax.set_ylabel('Lateral change (mm)');ax.set_xlabel('Seconds from entry')
axes[0,0].legend(ncol=3,fontsize=9)
ax=axes[2,0]
r=[x for x in csv.DictReader(open('sim_closed_hold_clone.csv')) if float(x['start'])==78]
t=(np.array([int(x['t_ns']) for x in r])-O['sim_closed'])*1e-9
g=interp(t,ts,gt[:,:2]);u=np.array([float(r[0]['normal_y']),-float(r[0]['normal_x'])])
s=np.array([float(x['sigma_lon']) for x in r])*2e3
ax.fill_between(t,-s,s,color='#bfe8e8',label='Model ±2σ')
ax.plot(t,(g-g[0])@u*1e3,color='#161f29',label='GT')
ax.plot(t,[float(x['M_lon'])*1000 for x in r],color='#008c91',label='M')
ax.set_title('SIM  /  unresolved longitudinal creep',loc='left');ax.set_ylabel('Longitudinal change (mm)');ax.set_xlabel('Bag time (s)');ax.legend(fontsize=9)
ax=axes[2,1]
for arm,col,label in [('l7_hold','#008c91','Recorded'),('zero/l7_zero','#c03945','Forced wheel zero'),('l7_wrong','#7547ae','Forced stop')]:
 z=np.load(arm+'_pub1.npz');t=(z['h']-O['l7'])*1e-9;m=(t>=952.627)&(t<=971.804);p=z['x'][m,:2];v=np.linalg.norm(p-p[0],axis=1)
 ax.plot(t[m],v,color=col,lw=2,label=label);ax.scatter(t[m][-1],v[-1],s=30,color=col)
ax.set_title('Loop7  /  motion and loss of D output',loc='left');ax.set_ylabel('Distance from entry (m)');ax.set_xlabel('Bag time (s)');ax.legend(fontsize=9)
for ax in axes.flat:
 ax.grid(alpha=.2);ax.spines[['top','right']].set_visible(False)
fig.suptitle('FA73     Rear-axle contact model    /    frozen observations',weight='bold',fontsize=16)
fig.savefig('OVERVIEW.png',dpi=150)
