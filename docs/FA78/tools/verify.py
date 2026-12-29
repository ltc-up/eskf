"""Independent native baseline, final replay equality and RearTracker check."""
from pathlib import Path
import struct, subprocess, numpy as np, sys
from score import ROOT,REF,O,tracker
F=struct.Struct('<qqii10d')
DT=[('h','i8'),('r','i8')]+[(k,'f8') for k in 'x y z yaw pitch roll vx vy vz world_vx world_vy bgz sigma_x sigma_y'.split()]
for case in ('sim_closed','fault'):
    stem=case+'_base_arrival'; g=np.fromfile(stem+'_grid.bin',dtype='<i8').reshape(-1,2)
    ev=[z for z in F.iter_unpack(Path(stem+'.bin').read_bytes()) if z[1]<=g[-1,1]]
    ev.sort(key=lambda z:(z[0],z[2]))
    p=case+'_same_inventory_ideal.bin'
    with open(p,'wb') as f:
        for h,r,i,fl,*v in ev:f.write(F.pack(h,h,i,fl,*v))
    grid=case+'_same_inventory_last_grid.bin'
    g[-1:,:][:,0:1].repeat(2,axis=1).astype('<i8').tofile(grid)
    for arm,mode in [('A','finite'),('B','projection')]:
        dest=case+'_same_inventory_'+arm+'.csv'
        with open(case+'_same_inventory_'+arm+'.log','w') as f:
            subprocess.run(['./core15',case+'_seed.txt',p,grid,dest,mode],check=True,stderr=f)
        a=Path(dest).read_text().splitlines()[-1].split(',')
        b=Path(stem+'_'+arm+'.csv').read_text().splitlines()[-1].split(',')
        assert a[0]==b[0]
        d=np.max(abs(np.array(a[2:],float)-np.array(b[2:],float)))
        print(case,arm,'same physical inventory state plus marginal sigma max',d)
        assert d<1e-9
    a=np.genfromtxt(stem+'_native.csv',delimiter=',',names=True,dtype=DT);b=np.load(REF/(case+'_C_pub0.npz'))
    h,ia,ib=np.intersect1d(a['h'],b['h'],return_indices=True)
    d=np.column_stack([a['x'][ia],a['y'][ia]])-b['x'][ib,:2];err=np.linalg.norm(d,axis=1)*1000
    print(case,'same Header baseline n/rms/p99/max mm',len(h),np.sqrt(np.mean(err**2)),np.quantile(err,.99),max(err))
    assert np.sqrt(np.mean(err**2))<.2
z=np.genfromtxt('fault_base_arrival_B.csv',delimiter=',',names=True,dtype=DT)
d,fail=tracker(z['h'],np.column_stack([z['x'],z['y']]),np.column_stack([z['world_vx'],z['world_vy']]),z['yaw'])
with open('tracker_native_check.csv','w') as f:subprocess.run(['./tracker_check','fault_base_arrival_B.csv'],check=True,stdout=f)
a=np.loadtxt('tracker_native_check.csv',delimiter=',',dtype=[('h','i8'),('x','f8'),('y','f8')])
assert np.array_equal(a['h'],z['h'][:len(a)])
e=np.max(abs(np.column_stack([a['x'],a['y']])-d[:len(a)]))
assert e<1e-10 and np.isfinite(d).all()
print('Native RearTracker vs common Python implementation',len(a),'max difference',e,'PASS')
print('PASS')
