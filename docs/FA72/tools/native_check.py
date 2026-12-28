"""Dense augmented Joseph vs passive implementation on a real recorded short window."""
import mmap,json
import numpy as np
from clone_diag import D,tracefile,index,records,config,ORIG,jrear,position,jr,operations,advance,SOURCES
k='fault';l=config(k);maxerr=0.;count=0;checks=dict(predict_max=0.,update_max=0.,step_max=0.,skipped_probe=0)
with open(tracefile(k),'rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
 idx=index(buf);idx=[v for v in idx if ORIG[k]+193220000000<=v[0]<ORIG[k]+193720000000]
 for et,a,b in idx:
  rs=list(records(buf,a,b));step=rs[-1][-1]
  if count==0:
   P=step['P0'];J=jrear(step['R0'],l);A=np.block([[P,P@J.T],[J@P,J@P@J.T]])
   X=P@J.T;B=J@P@J.T;c=np.zeros(2);dense_c=np.zeros(2);L=np.zeros((len(SOURCES),2))
  ops=[]
  for _,_,t,e,tx,et,kind,m in rs[:-1]:
   if kind=='ESKF_PRED':
    F,G,Q=(m[z] for z in ('F','G','Q'));M=np.eye(17);M[:15,:15]=F
    A=M@A@M.T;A[:15,:15]+=G@Q@G.T
   elif kind.startswith('ESKF_UPD:') and m['status'][0,0] and m['K'].size:
    H,R,r,K=(m[z] for z in ('H','R','r','K'));Ha=np.zeros((H.shape[0],17));Ha[:,:15]=H
    S=Ha@A@Ha.T+R;Ka=np.linalg.solve(S,Ha@A).T
    maxerr=max(maxerr,float(np.max(abs(Ka[:15]-K))))
    dense_c+=(Ka[15:]@r).ravel();T=np.eye(17);T[6:9,6:9]=jr((K@r).ravel()[6:9]);V=np.eye(17)-Ka@Ha
    A=T@(V@A@V.T+Ka@R@Ka.T)@T.T
  step_tuple=(0,et,'',step,[(q[6],q[7]) for q in rs[:-1] if q[6]=='ESKF_PRED' or q[6].startswith('ESKF_UPD:')])
  op=operations(step_tuple,checks);c,X,B,L=advance(c,X,B,L,op,checks)
  maxerr=max(maxerr,float(np.max(abs(A[:15,:15]-step['P1']))),float(np.max(abs(A[:15,15:]-X))),float(np.max(abs(A[15:,15:]-B))),float(np.max(abs(c-dense_c))))
  count+=1
  if count>=40:break
assert count==40 and maxerr<1e-10,(count,maxerr)
print(json.dumps(dict(native_steps=count,max_dense_augmented_error=maxerr,pass_=True),indent=2))
