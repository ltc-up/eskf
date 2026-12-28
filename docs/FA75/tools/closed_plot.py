"""Compare all closed-loop samples, retaining their own Header."""
from score import *
from mcap.reader import make_reader
import struct
import matplotlib.pyplot as plt
for case in ('sim_closed','fault'):
 fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
 for name,base,color in [('FA74B',D.parent/'FA74B_20261228','#3267b0'),('FA75',D,'#cb510b')]:
  rows=[]
  for path in sorted((base/f'closed_v3_{case}/ros_full/bag').glob('*.mcap')):
   with path.open('rb') as fd:
    for _,_,msg in make_reader(fd,validate_crcs=True).iter_messages(topics=['/A/shadow/D']):
     sec,ns=struct.unpack_from('<iI',msg.data,4)
     rows.append(((sec*10**9+ns-O[case])*1e-9,*struct.unpack_from('<2d',msg.data,36)))
  data=np.asarray(rows);t=data[:,0];p=data[:,1:];g=interp(t,ts,gt[:,:2],.15)
  for ax,(a,b,lon) in zip(axs.flat,[(78,97,1),(192.72,199.5,0),(229.15,253.06,0),(378.47,411.44,0)]):
   u,n=axis(np.interp(a,ts,gy));m=(t>=a)&(t<=b);v=u if lon else n
   if name=='FA74B':ax.plot(t[m],(g[m]-g[m][0])@v*1000,'k--',label='GT')
   ax.plot(t[m],(p[m]-p[m][0])@v*1000,color=color,label=name+' D')
   ax.grid(alpha=.25);ax.set(xlabel='Time [s]',ylabel=('Longitudinal' if lon else 'Lateral')+' displacement [mm]')
 axs[0,0].legend();fig.suptitle(case+' · Seed–NDT closed loop · rear axle, fixed entry axes')
 fig.savefig(case+'_closed.png',dpi=150);plt.close(fig)
