import numpy as np,json,csv,os
from pathlib import Path
wins=json.load(open('windows.json'))
wr=csv.writer(open('phase_sensitivity.csv','w'));wr.writerow('window mode phase_ms p95_mm improvement_pct'.split())
for w,(a,b) in wins.items():
 base={}
 for m in ["B","C20","C50"]:
  d=np.load(m+".npz");t=d["t"];k=(t>=a)&(t<=b);p=d["x"][k,:2];t=t[k]-a
  for j in range(20):
   g=np.arange(t[0]+20000000+j*1000000,t[-1]-20000000,20000000)
   x=np.stack([np.interp(g,t,h) for h in p.T],1)
   if m=='B':
    ch=x[2:]-x[:-2];n=np.c_[-ch[:,1],ch[:,0]]/np.maximum(1e-10,np.linalg.norm(ch,axis=1)[:,None]);base[j]=[n]
   s=np.percentile(abs((np.diff(x,2,axis=0)*base[j][0]).sum(1)*500),95)
   if m=='B':base[j].append(s)
   wr.writerow([w,m,j,s,100*(1-s/base[j][1])])
wr=None
r=list(csv.DictReader(open('phase_sensitivity.csv')))
for m in ["C20","C50"]:
 x=[float(a['improvement_pct']) for a in r if a['mode']==m]
 print(m,np.round(np.percentile(x,[0,5,50,95,100]),2),sum(np.array(x)>=40),len(x))
