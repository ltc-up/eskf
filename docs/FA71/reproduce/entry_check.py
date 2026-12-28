import mmap,csv
import numpy as np
from analyze_full import D,ORIG,records,index
W=dict(sim_closed=193.22,fault=193.22,l44=155,l7=1001)
def first(path,begin):
 with open(path,'rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  for et,a,b in index(buf):
   if et<begin:continue
   for _,_,t,e,tx,et,kind,m in records(buf,a,b):
    if kind=='ESKF_PRED' and t>=begin:
     return t,{k:m[k] for k in ('x0','R0','P0')}
 raise ValueError(path)
rows=[]
for k,a in W.items():
 begin=ORIG[k]+round(a*1e9)
 t,base=first(D/f'{k}_eskf.bin',begin)
 for mode in ['mean','cov']:
  tc,c=first(D/f'{k}_cf_{mode}_entry.bin',begin)
  rows.append(dict(case=k,mode=mode,baseline_stamp_ns=t,cf_stamp_ns=tc,
   **{key+'_max_abs_diff':float(np.max(abs(base[key]-c[key]))) for key in base}))
with (D/'ENTRY_STATE_CHECK.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
print(rows)
