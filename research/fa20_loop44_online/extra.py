import csv,numpy as np,json
from scipy.ndimage import uniform_filter1d
w=json.load(open('windows.json'))
for k in ['B','C20','C50']:
 a=[]
 for name in w:
  d=np.load(name+'.'+k+'.npz');p=np.load(name+'.B.npz')['p'];m=(p[:,6]>30)&(abs(uniform_filter1d(p[:,5],15))>.08)
  xy=np.hypot(d['lat'],d['lon']);a.append(xy[m])
  if name=='lap4':print('lap4 fast XY',k,np.percentile(xy[m],95))
 print('all fast XY',k,np.percentile(np.concatenate(a),95))
 print('5-20Hz lateral 2nd power',np.mean([float(r['rms_ratio'])**2 for r in csv.DictReader(open('spectra.csv')) if r['mode']==k and r['low']=='5' and r['signal']=='lateral_second_mm']))
a=np.load('A.npz');s=np.load('Seed.npz');u,i,j=np.intersect1d(a['t'],s['t'],return_indices=True);d=abs(a['x'][i]-s['x'][j])
t=np.loadtxt('timing.csv',dtype='i8',delimiter=',')
for h in u[d.max(1)>0]:
 print('different A Seed',h,t[(t[:,1]==h)&np.isin(t[:,0],[15,16]),:6])
for m in ['A','B','C20','C50']:
 d=np.load('kin/'+m+'_100ms.npz')
 for l in ['lap0','lap4']:
  mask=(d['mid_ns']>=w[l][0]+50000000)&(d['mid_ns']<w[l][1]-50000000)
  print(m,l,'pv100',np.percentile(np.linalg.norm(d['base'][mask],axis=1),95))
