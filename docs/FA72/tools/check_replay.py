import json
import numpy as np
from clone_diag import D
out=[]
for k in ('sim_closed','fault','l44','l7'):
 for i in range(4):
  a=np.load(D.parent/'FA69_20261228'/f'{k}_A{i}.npz');b=np.load(D/f'{k}_pub{i}.npz')
  out.append(dict(case=k,stream=['Raw','D','Seed','C20'][i],equal=all(np.array_equal(a[f],b[f],equal_nan=True) for f in 'hrx'),n=len(a['h'])))
(D/'PUBLICATION_REPLAY_EQUALITY.json').write_text(json.dumps(out,indent=2));assert all(x['equal'] for x in out);print('16 streams equal')
