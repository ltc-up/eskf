import csv,collections,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent
W=[('sim_closed',76.54,97.54),('fault',193.22,198.42),('l44',155,182.9),('l7',1001,1168)]
data=collections.defaultdict(list)
for fn,typ in [('ESKF_PROPAGATION_BUDGET.csv','pred'),('ESKF_UPDATES.csv','upd'),('ESKF_STATES.csv','state'),('NDT_DETAILS.csv','ndt')]:
 with open(D/fn) as f:
  for r in csv.DictReader(f):
   k=r['case'];t=float(r.get('t_s') or r.get('measurement_t_s'))
   if any(k==kk and a<=t<=b for kk,a,b in W):data[k,typ].append(r)
for k,a,b in W:
 fig,axs=plt.subplots(3,2,figsize=(14,12),constrained_layout=True);ax=axs.ravel()
 def rows(typ):return [r for r in data[k,typ] if a<=float(r.get('t_s') or r.get('measurement_t_s'))<=b]
 def accum(rr,fn):
  z=collections.defaultdict(float)
  for r in rr:z[round(float(r['t_s'])*10)/10]+=fn(r)
  t=sorted(z);return t,np.cumsum([z[x] for x in t])
 pred=rows('pred');upd=[r for r in rows('upd') if r['accepted']=='1' and r['final_step_match']=='1']
 for rr,label in [(pred,'IMU propagation'),(upd,'all accepted updates')]:
  t,v=accum(rr,lambda r:float(r['var1'])-float(r['var0']));ax[0].plot(t,v,label=label)
 ax[0].set_title('01 Cumulative signed lateral variance change · m²')
 for fields,label in [(['p_v','v_v'],'velocity terms'),(['p_theta','v_theta','theta_theta'],'attitude terms'),(['p_ba','v_ba','theta_ba','ba_ba'],'accel bias terms'),(['Q_gyro','Q_accel'],'white noise')]:
  t,v=accum(pred,lambda r:sum(float(r[f]) for f in fields));ax[1].plot(t,v,label=label)
 ax[1].set_title('02 Selected propagated terms incl. signed cross terms · m²')
 st=rows('state')
 for f in ['lat_pv','lat_p_theta_0','lat_p_theta_1','lat_p_theta_2']:
  ax[2].plot([float(r['t_s']) for r in st],[float(r[f]) for r in st],label=f)
 ax[2].set_title('03 Position cross covariance (mixed units)')
 for f in ['ba_x','ba_y','ba_z']:
  ax[3].plot([float(r['t_s']) for r in st],[float(r[f]) for r in st],label=f)
 ax[3].set_title('04 Accelerometer bias · m/s²')
 for f in ['bg_x','bg_y','bg_z']:
  ax[4].plot([float(r['t_s']) for r in st],[float(r[f]) for r in st],label=f)
 ax[4].set_title('05 Gyroscope bias · rad/s')
 for src in ['NHC','LIDAR','WHEEL','KISTLER']:
  rr=[r for r in upd if r['source']==src]
  if rr:
   t,v=accum(rr,lambda r:float(r['rear_lat_delta_m']));ax[5].plot(t,v*1000,label=src)
 ax[5].set_title('06 Signed cumulative rear lateral updates · mm')
 for aa in ax:
  aa.set_xlabel('physical time relative to bag origin · s');aa.grid(True);aa.legend(fontsize=8)
 fig.suptitle(f'FA71 covariance budget | {k} {a}–{b} s')
 fig.savefig(D/'plots'/f'budget_{k}_{a:g}_{b:g}.png',dpi=135);plt.close(fig)
