from score import *
import matplotlib.pyplot as plt
colors={'FA74BD':'#e58c25','GT':'#111111','D':'#cf3440','Raw':'#2467bf','B27':'#8044ba','FA73D':'#888888','FA75D':'#009fae','FA75Raw':'#138549'}
for k in ['sim_closed','fault']:
 o=O[k];tr=tracks(k);tr.pop('B15')
 os.chdir('../FA73')
 tr['FA73D']=load(k,'hold',1)
 os.chdir('../FA74B_20261228')
 tr['FA74BD']=load(k,'DIR',1)
 os.chdir(D)
 tr['FA75Raw']=load(k,'C',0);tr['FA75D']=load(k,'C',1)
 h=tr['FA75D'][0];t=(h-o)*1e-9
 g=interp(t,ts,gt[:,:2],.15)
 def finish(fig,name):
  fig.tight_layout();fig.savefig(f'FA75_{k}_{name}.png',dpi=140);plt.close(fig)
 fig,ax=plt.subplots(figsize=(9,7))
 ax.plot(*g.T,'k--',lw=1,label='GT')
 for name,(hh,p,_,_) in tr.items():
  ax.plot(*p.T,color=colors.get(name),lw=.8,label=name)
 ax.set_aspect('equal',adjustable='datalim');ax.set(xlabel='Map x [m]',ylabel='Map y [m]',title=k+' · rear axle')
 ax.legend(ncol=3);ax.grid(alpha=.2);finish(fig,'global')
 for a,b in [(78,97),(192.72,199.5),(229.15,253.06),(378.47,411.44)]:
  u,n=axis(np.interp(a,ts,gy))
  fig,axs=plt.subplots(2,2,figsize=(12,8))
  for name,(hh,p,_,v) in tr.items():
   tt=(hh-o)*1e-9;m=(tt>=a)&(tt<=b)
   if m.sum()<2:continue
   q=p[m];rel=q-q[0];gg=interp(tt[m],ts,gt[:,:2],.15);e=q-gg
   col=colors.get(name)
   axs[0,0].plot(rel@u*1000,rel@n*1000,color=col,label=name)
   axs[0,1].plot(tt[m]-a,rel@u*1000,color=col,label=name)
   axs[1,0].plot(tt[m]-a,e@n*1000,color=col,label=name)
   if v is not None:axs[1,1].plot(tt[m]-a,v[m,1]*1000,color=col,label=name)
  tt=t[(t>=a)&(t<=b)];gg=interp(tt,ts,gt[:,:2],.15)
  axs[0,0].plot((gg-gg[0])@u*1000,(gg-gg[0])@n*1000,'k--',label='GT')
  axs[0,0].set_aspect('equal',adjustable='datalim')
  for ax,title in zip(axs.flat,['Entry aligned XY [mm]','Longitudinal change [mm]','Lateral GT error [mm]','Body vy [mm/s]']):
   ax.set_title(title);ax.grid(alpha=.2)
  axs[0,0].legend(ncol=2,fontsize=8)
  fig.suptitle(f'{k} · {a}–{b} s');finish(fig,f'{a:g}')
 fig,axs=plt.subplots(3,1,figsize=(11,8))
 rr=[r for r in csv.DictReader(open(f'{k}_C_clone.csv')) if float(r['start'])==78 and float(r['end'])==97]
 tt=(np.array([int(r['t_ns']) for r in rr])-o)*1e-9
 for ax,axisname in zip(axs[:2],['lat','lon']):
  for key in ['M','C']:
   ax.plot(tt,[float(r[key+'_'+axisname])*1000 for r in rr],label=key)
  key='sigma_relative' if axisname=='lat' else 'sigma_lon'
  ax.plot(tt,[float(r[key])*1000 for r in rr],label='relative σ')
  ax.set_ylabel(axisname+' [mm]');ax.legend()
 z=np.load(f'{k}_C_state.npz');tt=(z['t']-o)*1e-9;m=(tt>=78)&(tt<=97)
 euler=Rotation.from_matrix(z['R'][m]).as_euler('xyz')
 axs[2].plot(tt[m],euler[:,0],label='roll');axs[2].plot(tt[m],euler[:,1],label='pitch')
 axs[2].plot(tt[m],z['x'][m,3,0],label='ba x');axs[2].plot(tt[m],z['x'][m,3,1],label='ba y')
 axs[2].set_ylabel('rad / m s⁻²');axs[2].legend(ncol=4)
 for ax in axs:ax.grid(alpha=.2)
 finish(fig,'cross_time')
