import csv, math
import numpy as np
from replay import Model,K
t0=10**9;dt=10**7
rows=[]
for mode in ['vel','hybrid','colored','sep_vel','sep_hybrid','contact','axial_contact','causal_axial','causal_taper']:
  for v in [.05,.15,.50]:
    for optical in [False,True]:
      m=Model(mode,t0,np.zeros(6),0.,0.,np.zeros(3),np.zeros(3))
      m.status=0;m.status_t=t0
      ref=0.;last=0.
      for i in range(1,171):
        t=t0+i*dt;s=i*.01
        vy=v*np.clip((s-.5)/.2,0,1)
        ref+=(last+vy)*.005
        ay=v/.2 if .5<=s<.7 else 0.
        # exact synthetic body specific force and no rotation.
        m.ingest(t,0,np.array([0.,0.,0.,0.,ay,9.80665]))
        m.status_t=t
        m.ingest(t,3,np.zeros(4))
        if optical:m.ingest(t,1,np.array([0.,vy,abs(vy)]))
        last=vy
      eig=np.linalg.eigvalsh(m.P).min()
      assert eig>=-1e-9 and np.isfinite(m.x).all()
      rows.append(dict(mode=mode,optical=int(optical),speed_mps=v,truth_mm=ref*1000,estimated_mm=m.x[1]*1000,error_mm=(m.x[1]-ref)*1000,min_eig=eig))
      if optical or mode in ('hybrid','colored','sep_hybrid','contact','axial_contact','causal_axial','causal_taper'):assert m.x[1]>0.
# Lever-arm sign check: a 0.05 rad/s yaw rate, zero rear vy, no artificial side velocity.
m=Model('vel',t0,np.zeros(6),0.,0.,np.zeros(3),np.zeros(3))
m.status=0
for i in range(1,101):
    t=t0+i*dt;m.ingest(t,0,np.array([0.,0.,.05,0.,0.,9.80665]));m.status_t=t;m.ingest(t,1,np.array([0.,K[0]*.05,K[0]*.05]))
assert abs(m.x[4])<1e-6
with open('SYNTHETIC.csv','w') as f:
 w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('54 side-motion deterministic tests and one lever check: completed. Unobserved constant/ramp behavior is reported, not all arms pass motion accuracy.')
