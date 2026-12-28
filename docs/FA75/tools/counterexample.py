import numpy as np
import matplotlib.pyplot as plt
import csv
fig,axs=plt.subplots(3,2,figsize=(12,8),sharex=True,layout='constrained')
for f,label,col in [('old','FA74B','#bb423e'),('final','FA75','#008775')]:
 x=np.genfromtxt(f+'_events.csv',names=True,delimiter=',',dtype=float)
 z=x[(x['speed']==.15)&(x['mode']==1)&(x['available']==1)]
 t=z['i']*.01
 for ax,field,k,title in zip(axs.flat,['post_y','post_vy','Kp','Kv','roll','active'],[1000,1,1,1,180/np.pi,1],
     ['Map Y [mm]','Map Vy [m/s]','K(position Y)','K(velocity Y)','Roll component [deg]','Gate eligible']):
  ax.plot(t,z[field]*k,color=col,label=label);ax.set_title(title);ax.grid(alpha=.25)
axs[0,0].plot(t,z['truth']*1000,'k--',label='GT');axs[0,1].plot(t,z['vy'],'k--')
axs[0,0].legend()
for ax in axs[2]:ax.set_xlabel('Time [s]')
fig.savefig('SLIP.png',dpi=150)
