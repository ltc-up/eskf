import mmap,json
from pathlib import Path
import numpy as np
from analyze_full import records
D=Path(__file__).resolve().parent
out=[]
for k in ['sim_closed','fault','l44','l7']:
 errs={n:0. for n in ['S','K','P_current','x_current']};count=0
 with open(D/f'{k}_prod.bin','rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for _,_,t,e,tx,et,kind,m in records(buf):
   if not kind.startswith('PROD_UPD:') or not m['status'][0,1]:continue
   H,R,Phh,Pch=(m[x] for x in ('H','R','Phh','Pch'))
   S=H@Phh@H.T+R
   K=np.linalg.solve(S,H@Pch.T).T
   P=m['P0']-K@S@K.T
   x=m['x0']+K@m['r']
   for name,delta in [('S',S-m['S']),('K',K-m['K']),('P_current',P-m['P1']),('x_current',x-m['x1'])]:
    errs[name]=max(errs[name],float(np.max(abs(delta))))
   count+=1
 out.append(dict(case=k,updates=count,max_abs_error=errs))
(D/'PROD_NUMERICAL_CHECKS.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
assert all(max(r['max_abs_error'].values())<1e-9 for r in out)
