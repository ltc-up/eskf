from score import *
import json
def skew(v):
 x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
rows=[];modes=[]
for k in ['sim_closed','fault']:
 z=np.load(f'{k}_C_state.npz');h=z['t'];t=(h-O[k])*1e-9
 R=z['R'];P=z['P'];lever=np.array([1.465,-.172,.353])
 p=z['x'][:,0,:]-np.einsum('nij,j->ni',R,lever)
 J=np.zeros((len(h),2,15));J[:,:,:2]=np.eye(2)
 J[:,:,6:9]=(R@skew(lever))[:,:2,:]
 V=J@P@J.transpose(0,2,1)
 g=interp(t,ts,gt[:,:2],.15);err=p[:,:2]-g
 ok=np.isfinite(err).all(1)
 nees=np.einsum('ni,ni->n',err,np.linalg.solve(V,err[...,None])[...,0])
 lat=np.column_stack([-np.sin(np.interp(t,ts,gy)),np.cos(np.interp(t,ts,gy))])
 var=np.einsum('ni,nij,nj->n',lat,V,lat)
 roll=Rotation.from_matrix(R).as_euler('xyz')[:,0]
 pitch=Rotation.from_matrix(R).as_euler('xyz')[:,1]
 lidar=np.load(f'{k}_C_lidar.npz');lt=(lidar['t']-O[k])*1e-9;nis=lidar['v'][:,0]
 for a,b in [(0,412),(78,97),(123,140.59),(193.22,198.42),(229.15,253.06),(378.47,411.44)]:
  m=ok&(t>=a)&(t<=b);n=(lt>=a)&(lt<=b)
  if m.sum()<2:continue
  e=np.sum(err[m]*lat[m],axis=1);sigma=np.sqrt(np.maximum(var[m],0))
  rows.append(dict(case=k,start=a,end=b,n=m.sum(),xy_nees_mean=np.mean(nees[m]),xy_nees_p95=np.percentile(nees[m],95),
    abs_lat_2sigma_coverage=np.mean(abs(e)<=2*sigma),abs_lat_sigma_mean_mm=sigma.mean()*1000,
    roll_bay_corr_median=np.median(P[m,6,13]/np.sqrt(P[m,6,6]*P[m,13,13])),
    pitch_bax_corr_median=np.median(P[m,7,12]/np.sqrt(P[m,7,7]*P[m,12,12])),
    posvel_cross_norm_mean=np.linalg.norm(P[m,:3,3:6],axis=(1,2)).mean(),
    min_eigen=np.linalg.eigvalsh(P[m]).min(),lidar_nis_mean=np.mean(nis[n]) if n.any() else ''))
 z=np.genfromtxt(f'{k}_C_mode.csv',delimiter=',',names=True)
 for x in z:modes.append(dict(case=k,t_s=(int(x['t_ns'])-O[k])*1e-9,reason=int(x['reason']),active=int(x['active']),speed=x['speed']))
save('COVARIANCE',rows);save('MODE_TRANSITIONS',modes)
