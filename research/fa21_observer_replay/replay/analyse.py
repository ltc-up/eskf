import numpy as np,json,csv,sys
from scipy.spatial.transform import Rotation as R
from pathlib import Path
F=Path(sys.argv[1]);wins=json.load(open(F/'windows.json'));lo=wins['lap0'][0];hi=wins['lap7'][1]
def q(x):return np.percentile(abs(x),95)
def rms(x):return np.mean(x*x)**.5
a=np.loadtxt('local.dat');m=(a[:,0]>=lo)&(a[:,0]<hi)&(a[:,1]>30)
b=a[m];print('local',len(b),'closure',abs(b[:,8:11]+b[:,11:14]+b[:,14:17]-b[:,17:20]).max())
for j in [0,1]:
 x=b[:,17+j];print('axis',j,'mean_rms_p95mm_projection',[(round(y.mean()*1e3,3),round(rms(y)*1e3,3),round(q(y)*1e3,3),round(y@x/(x@x),4)) for y in b[:,8+j:20:3].T])
print('rho lat vs yaw innovation, vx*yaw',np.corrcoef(np.c_[b[:,18],b[:,7],b[:,1]*b[:,7]].T)[0])
c=np.loadtxt('contrib.dat');o=open('gain_summary.csv','w');w=csv.writer(o);w.writerow('source dim n pX pY pZ vX vY vZ roll pitch yaw bgX bgY bgZ'.split())
for k in [0,1]:
 for i in range(6 if k else 2):
  z=c[(c[:,1]==k)&(c[:,2]==i)&(c[:,3]>30)&(c[:,0]>=lo)&(c[:,0]<hi)]
  w.writerow(['NDT' if k else 'K',i,len(z),*np.percentile(abs(z[:,4:]),95,axis=0)])
o.close()
p=np.loadtxt('pred.dat');dt=(p[:,1]-p[:,0])*1e-9
o=open('relative.csv','w');w=csv.writer(o);w.writerow('group mode target_ms n dt_mean lon_mean lat_mean lon_rms lat_rms lon_p95 lat_p95 yaw_rms_deg log_trans_rms log_rot_rms_deg lon_v_corr lat_wz_corr lon_ax_corr'.split())
for j in range(4):
 i=19+j*10
 d=p[:,i:i+3]-p[:,12:15];ref=R.from_quat(p[:,15:19]);r=ref.inv()*R.from_quat(p[:,i+3:i+7]);phi=r.as_rotvec();rho=ref.inv().apply(d);th=np.linalg.norm(phi,axis=1)[:,None].clip(1e-5)
 u=np.cross(phi,rho);rho=rho-.5*u+((1-th/(2*np.tan(.5*th)))/th**2)*np.cross(phi,u)
 for h in [1,2,4,10,20]:
  for name,g in {'all':p[:,3]>0,'fast':p[:,3]>30,'turn':(p[:,3]>30)&(abs(p[:,8])>.08),'straight':(p[:,3]>30)&(abs(p[:,8])<.03),'lap4':(p[:,0]>=wins['lap4'][0])&(p[:,0]<wins['lap4'][1])}.items():
   m=g&(p[:,2]==h)&(abs(dt-h*.05)<.01)&(p[:,1]<hi)
   z=d[m];x,y=z[:,:2].T
   w.writerow([name,j,h*50,sum(m),dt[m].mean(),x.mean(),y.mean(),rms(x),rms(y),q(x),q(y),np.degrees(rms(phi[m,2])),rms(np.linalg.norm(rho[m],axis=1)),np.degrees(rms(np.linalg.norm(phi[m],axis=1))),np.corrcoef(x,p[m,3])[0,1],np.corrcoef(y,p[m,8])[0,1],np.corrcoef(x,p[m,9])[0,1]])
o.close()
