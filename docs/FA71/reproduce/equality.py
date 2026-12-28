from pathlib import Path
import numpy as np,csv,json
E=Path('..');rows=[]
for k in ['sim_closed','fault','l44','l7']:
 for i in range(4):
  a=np.load(E/'FA69_20261228'/f'{k}_A{i}.npz');b=np.load(f'{k}_trace{i}.npz')
  d=dict(case=k,output=['raw','D','seed','C20'][i],baseline_n=len(a['h']),trace_n=len(b['h']))
  for f in 'hrx':
   d[f+'_equal']=bool(np.array_equal(a[f],b[f],equal_nan=True))
  if a['x'].shape==b['x'].shape:d['max_x_difference']=float(np.max(np.abs(a['x']-b['x'])))
  rows.append(d)
 a=np.loadtxt(E/'FA68_20261227/extended'/f'{k}.states',delimiter=',');b=np.loadtxt(f'{k}.states',delimiter=',')
 d=dict(case=k,output='B27',baseline_n=len(a),trace_n=len(b),h_equal=bool(a.shape==b.shape and np.array_equal(a[:,0],b[:,0])),x_equal=bool(a.shape==b.shape and np.array_equal(a,b)))
 if a.shape==b.shape:d['max_x_difference']=float(np.max(abs(a[:,1:]-b[:,1:])))
 rows.append(d)
with open('EQUALITY.csv','w') as f:
 w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
for r in rows:print(r)
