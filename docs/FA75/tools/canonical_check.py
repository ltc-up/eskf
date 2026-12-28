import numpy as np,csv
from pathlib import Path
with open('CANONICAL_CHECK.csv','w') as f:
 w=csv.writer(f);w.writerow(['case','arm','stream','n','same_headers','max_pose_twist_diff'])
 for k in ['fault','sim_closed']:
  for a,b in [('REF','../FA74B_20261228/'+k+'_REF'),('DIR',k+'_C')]:
   for i in range(4):
    x=np.load(f'{k}_{a}_pub{i}.npz');y=np.load(b+f'_pub{i}.npz')
    w.writerow([k,a,i,len(x['h']),np.array_equal(x['h'],y['h']),np.max(abs(x['x']-y['x']))])
