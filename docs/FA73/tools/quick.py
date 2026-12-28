import sys,numpy as np
sys.path.insert(0,'../FA70_20261228')
from analyze import *
for k in ['fault','sim_closed']:
 for tag in ['A','off','ideal','S','native','real','wrong']:
  path=Path('../FA69_20261228/'+k+'_A1.npz' if tag=='A' else k+'_'+tag+'_pub1.npz')
  if not path.exists():continue
  z=np.load(path);t=(z['h']-O[k])*1e-9;x=z['x'];g=interp(t,ts,gt[:,:2],.15);e=x[:,:2]-g;y=np.interp(t,ts,gy);lat=-np.sin(y)*e[:,0]+np.cos(y)*e[:,1]
  low=np.linalg.norm(x[:,7:9],axis=1)<8
  print(k,tag,len(t),np.round([np.sqrt(np.nanmean(np.sum(e*e,1)))*1000,np.nanmax(abs(np.diff(lat))[low[1:]&low[:-1]])*1000]+[np.ptp(x[(t>=a)&(t<=b),:2]@axis(np.interp(a,ts,gy))[1])*1000 for a,b in [(76.54,97.54),(77,97),(193.22,198.42),(122.55,140.56),(228.72,253.03),(378.01,411.54)]],3))
