import numpy as np,csv,json
g=np.load('epochs_all-usable.npz');t=g['t']
q=list(csv.DictReader(open('match.csv')))
bad=np.array([int(r['scan_ns']) for r in q if r['converged']!='1' or r['success']!='1'])
k=np.searchsorted(bad,t).clip(1,len(bad)-1)
dt=np.minimum(abs(t-bad[k]),abs(t-bad[k-1]))*1e-9
for name,(l,h) in json.load(open('windows.json')).items():
 j=(t>=l)&(t<h)
 x=np.linalg.norm(g['B'],axis=1);y=np.linalg.norm(g['NDT'],axis=1)
 print(name,'G1',sum(j),'B,NDT corr',np.corrcoef(x[j],y[j])[0,1],'B>1m',sum(j&(x>1)),'near bad ±100ms',sum(j&(x>1)&(dt<=.1)))
 if name=='lap4':
  for mode in ['A','B','C20','C50','NDT','production']:
   a=g[mode][j];print(mode,'signed ENU',a.mean(0),'rmse',np.mean((a*a).sum(1))**.5)
  print('peak t and speed',t[j][x[j].argmax()],g['speed'][j][x[j].argmax()])
