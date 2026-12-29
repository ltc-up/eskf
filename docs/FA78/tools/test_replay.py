import numpy as np, pathlib, sys
from core6 import F,G,Model,History,clone
seed=np.load('sim_closed_seed.npz')
# Unit-level late event: output at t1 must not include t0+5 ms observation until receipt.
t=int(seed['h']);h1=t+10_000_000
imu=(h1,h1,0,0,*seed['held'],0.,0.,0.,0.)
wheel=(t+5_000_000,h1+10_000_000,1,1,.08,.08,.08,*([0.]*7))
a=History(Model(seed,'projection','none'));a.ingest(imu);before=a.at(h1).x.copy()
assert np.array_equal(a.at(h1).x,before)
a.ingest(wheel)
b=History(Model(seed,'projection','none'));b.ingest(wheel);b.ingest(imu)
assert np.array_equal(a.at(h1).x,b.at(h1).x) and np.array_equal(a.at(h1).P,b.at(h1).P)
assert not np.array_equal(a.at(h1).x,before)
# Compare a complete same-inventory arrival replay with Header-sorted replay.
for case in ('sim_closed','fault'):
  path=pathlib.Path(f'{case}_base_arrival.bin')
  grid=np.fromfile(f'{case}_base_arrival_grid.bin',dtype='<i8').reshape(-1,2)
  events=[r for r in F.iter_unpack(path.read_bytes()) if r[1]<=grid[-1,1]]
  e=sorted(events,key=lambda z:(z[0],z[2]))
  seed=np.load(f'{case}_seed.npz')
  for arm,policy in [('C','finite'),('D','projection')]:
    m=Model(seed,policy,'none')
    for h,r,i,f,*v in e:m.apply(h,i,f,np.array(v))
    q=np.load(f'{case}_base_arrival_{arm}.csv.final.npz')
    dx=float(np.max(abs(m.x-q['x'])));dP=float(np.max(abs(m.P-q['P'])))
    print(case,arm,'same inventory',len(e),'state max',dx,'P max',dP,flush=True)
    assert int(q['h'])==m.t and dx<1e-10 and dP<1e-10
print('PASS',flush=True)
