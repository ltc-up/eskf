"""Safety-oriented synthetic evidence dropout and actual side-motion diagnostics."""
import csv,numpy as np
from replay_radar import RadarModel,rp
rows=[];t0=10**9;dt=10_000_000
for speed in [.05,.15,.5]:
 for ramp in [.2,1.]:
  for gap in [False,True]:
   m=RadarModel('causal_taper',t0,np.zeros(6),0.,0.,np.zeros(3),np.zeros(3),legacy=False,radar=True)
   m.hold_evidence=True;m.hold_ns=250_000_000;m.mean_hold=True
   m.status=1;m.status_t=t0
   # Existing physically plausible stop, then synthetic acceleration. Radar
   # disappears around onset in gap cases; no map x/y truth is fed to estimator.
   truth=0.;prev=0.;active=0;first_exit=None;qualified_before=False
   for i in range(1,331):
    t=t0+i*dt;s=i*.01;vy=speed*np.clip((s-1.)/ramp,0,1);truth+=(prev+vy)*.005
    ay=speed/ramp if 1.<=s<1.+ramp else 0.
    m.ingest(t,0,np.array([0.,0.,0.,0.,ay,9.80665]))
    m.ingest(t,3,np.zeros(4))
    if i%6==0 and not(gap and 1.0<=s<=1.24):m.ingest(t,12,np.array([0.,vy,0.]))
    qual=m.axial_since is not None and t-m.axial_since>=250_000_000 and m.axial_evidence(t)
    if .8<=s<1.:qualified_before|=qual
    if s>=1 and not qual and first_exit is None:first_exit=s
    if vy>.02 and qual:active+=1
    prev=vy
   rows.append(dict(side_speed=speed,ramp_s=ramp,radar_dropout=int(gap),truth_mm=truth*1000,estimated_mm=m.x[1]*1000,qualified_before=int(qualified_before),first_exit_s=first_exit,qualified_during_motion_samples=active,min_P_eig=np.linalg.eigvalsh(m.P).min()))
   assert np.isfinite(m.x).all() and np.linalg.eigvalsh(m.P).min()>-1e-9 and m.x[1]>0.
with open('SYNTHETIC_HOLD.csv','w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
print('12 synthetic conditions finite/positive displacement; qualification and actual error reported, not deployment certification')
