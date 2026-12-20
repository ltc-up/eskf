import numpy as np,csv,sys
from pathlib import Path
p=np.loadtxt('pred.dat');F=Path(sys.argv[1]);d=np.load(F/'epochs_all-usable.npz')
t=d['t'];i=np.searchsorted(t,p[:,1]).clip(1,len(t)-1)
a=(p[:,1]-t[i-1])/(t[i]-t[i-1]);v=(1-a)*d['speed'][i-1]+a*d['speed'][i]
w=csv.writer(open('speed.csv','w'));w.writerow('ms n mode mean rms p95'.split())
for h in [1,2,4,10,20]:
 m=(p[:,2]==h)&(p[:,3]>30)&(a>=0)&(a<=1)&(t[i]-t[i-1]<300000000)
 for j in range(4):
  x=np.linalg.norm(p[m,26+10*j:29+10*j],axis=1)-v[m]
  w.writerow([h*50,m.sum(),j,x.mean(),np.mean(x*x)**.5,np.percentile(abs(x),95)])
