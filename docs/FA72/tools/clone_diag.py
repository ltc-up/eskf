"""Read-only passive XY cloning from FA71 native trace transactions."""
from pathlib import Path
import sys,mmap,math,csv,json,collections,zlib,os
import numpy as np
from scipy.spatial.transform import Rotation
D=Path(os.environ.get("FA72_DIR","/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA72_20261228")).resolve()
E=D.parent/'FA71_20261228'
sys.path.insert(0,str(E))
from analyze_full import records,ORIG,index,J,rear
import yaml
W={
 'sim_closed':[(0,46.139963),(46.139963,47.139963),(75.55,76.55),(76.54,88),(76.54,97.54),(97.53,98.53),(121.52,122.52),(122.52,140.59),(140.59,141.59),(191.73,192.72),(192.72,199.5),(192.73,198.42),(193.22,198.42),(198.445,199.5),(227.68,228.68),(228.68,253.07),(253.07,254.07),(376.98,377.98),(377.98,411.54),(411.54,412.54),(335.745,342)],
 'fault':[],
 'l44':[(66,78),(150,155),(155,182.9),(182.9,190),(905,912),(909.32,912),(916,918)],
 'l7':[(952.627,971.804),(1001,1011),(1001,1168),(1168,1178)]}
W['fault']=W['sim_closed'].copy()
SOURCES=('NDT_XYZ','NDT_RPY','WHEEL','KISTLER','NHC','OTHER','PRE_ANCHOR_REPLAY')
def skew(v):
 x,y,z=v;return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
def jr(v):
 a=np.linalg.norm(v);s=skew(v)
 return np.eye(3)-(.5 if a<1e-7 else (1-np.cos(a))/a**2)*s+(1/6 if a<1e-7 else (a-np.sin(a))/a**3)*s@s
def jrear(R,l):
 j=np.zeros((2,15));j[:,:2]=np.eye(2);j[:,6:9]=(R@skew(l))[:2];return j
def position(m,l):return (m['x1'][0,:]-m['R1']@l)[:2]
def config(k):
 return np.array(yaml.safe_load((E/f'{k}.yaml').read_text())['/**']['ros__parameters']['extrinsics']['imu_bosch'][:3])
def tracefile(k):
 return D/f'{k}_publish.bin'
def transactions(buf):
 steps=[];ops=[];eid=None
 for a,b,t,e,tx,et,kind,m in records(buf):
  if not tx:continue
  if kind.startswith('TX_'):
   if kind=='TX_COMMIT' and steps:yield tx,steps
   steps=[];ops=[];eid=None
  elif e:
   if eid is not None and eid!=e and ops:raise ValueError(('unclosed event',eid,e,kind))
   eid=e
   if kind in ('ESKF_PRED',) or kind.startswith('ESKF_UPD:'):ops.append((kind,m))
   elif kind.startswith('ESKF_STEP:'):
    steps.append((e,et,kind,m,ops));ops=[];eid=None
def operations(step,checks):
 _,_,_,s,ops=step
 p=s['P0'];out=[]
 for kind,m in ops:
  if np.max(np.abs(m['P0']-p))>1e-9:
   checks['skipped_probe']+=1;continue
  if kind=='ESKF_PRED':
   F,G,Q=m['F'],m['G'],m['Q']
   err=np.max(np.abs(F@p@F.T+G@Q@G.T-m['P1']))
   checks['predict_max']=max(checks['predict_max'],float(err))
   out.append(('p',F));p=m['P1']
  elif m['status'][0,0] and m['K'].size:
   H,K,S,r,R=(m[n] for n in ('H','K','S','r','R'))
   dx=(K@r).ravel();T=np.eye(15);T[6:9,6:9]=jr(dx[6:9])
   A=np.eye(15)-K@H
   err=np.max(np.abs(T@(A@p@A.T+K@R@K.T)@T.T-m['P1']))
   checks['update_max']=max(checks['update_max'],float(err))
   out.append(('u',H,K,S,r,T,kind.split(':',1)[1]));p=m['P1']
 err=np.max(np.abs(p-s['P1']));checks['step_max']=max(checks['step_max'],float(err))
 if err>1e-8:raise ValueError(('step covariance not reconstructed',err,step[0],step[2]))
 return out
def advance(c,X,B,L,ops,checks):
 for op in ops:
  if op[0]=='p':X=op[1]@X
  else:
   _,H,K,S,r,T,source=op
   Kc=np.linalg.solve(S,H@X).T
   dc=(Kc@r).ravel();c=c+dc
   if source=='LIDAR':
    cols=(Kc*r.ravel()[None,:]);L[0]+=cols[:,:3].sum(axis=1);L[1]+=cols[:,3:].sum(axis=1)
   else:L[SOURCES.index(source) if source in SOURCES else 5]+=dc
   B=B-Kc@S@Kc.T
   X=T@(X-K@S@Kc.T)
   B=(B+B.T)*.5
 return c,X,B,L
class Window:
 def __init__(self,a,b,l,raw,pubs):
  self.pubs=pubs;self.raw=raw;self.a=a;self.b=b;self.l=l;self.anchor=None;self.ids=[];self.snap={};self.pos={};self.rows={};self.online=None;self.n=None;self.t0=None;self.closed=False
 def initialize(self,step,origin):
  e,t,_,s,_=step;R=s['R1'];p=position(s,self.l);J=jrear(R,self.l);P=s['P1']
  yaw=math.atan2(R[1,0],R[0,0]);self.n=np.array([-math.sin(yaw),math.cos(yaw)])
  self.anchor=e;self.t0=t;self.online=p.copy()
  self.ids=[e];self.pos={e:0};self.snap={e:(p.copy(),P@J.T,J@P@J.T,np.zeros((len(SOURCES),2)))}
 def process(self,tx,steps,origin,checks):
  if not steps or self.closed:return
  last_step=steps[-1]
  last_t=last_step[1];rel=(last_t-origin)*1e-9
  raw=self.raw
  i=int(np.searchsorted(raw[0],last_t));matched=False
  if i<len(raw[0]) and int(raw[0][i])==last_t:
   pp=position(last_step[3],self.l)
   marker=self.pubs.get((tx,last_t));ss=last_step[3]
   matched=bool(marker is not None and marker==fingerprint(ss["P1"],ss["R1"]) and np.max(abs(pp-raw[1][i,:2]))<1e-9 and np.max(abs(ss["R1"]-raw[2][i]))<1e-9)
  if self.anchor is None:
   if rel<self.a:return
   if rel>self.b:self.closed=True;return
   if not matched:return
   self.initialize(steps[-1],origin)
  elif rel>self.b:
   self.closed=True;return
  else:
   ids=[s[0] for s in steps]
   if self.anchor in ids:
    j=ids.index(self.anchor);s=steps[j][3];P=s['P1'];J=jrear(s['R1'],self.l)
    self.ids=[self.anchor];self.pos={self.anchor:0}
    L=np.zeros((len(SOURCES),2));L[-1]=position(s,self.l)-self.online
    self.snap={self.anchor:(position(s,self.l),P@J.T,J@P@J.T,L)}
    steps=steps[j+1:]
   else:
    known=next((self.pos[e] for e in ids if e in self.pos),len(self.ids))
    if known==0:raise ValueError('anchor missing')
    if known==len(self.ids):
     if steps[0][1]<self.t0:raise ValueError('missing anchor in replay')
    else:
     for e in self.ids[known:]:self.pos.pop(e,None);self.snap.pop(e,None)
     self.ids=self.ids[:known]
   for s in steps:
    e,t,_,m,_=s
    if t<self.t0:raise ValueError('pre-anchor step after anchor')
    c,X,B,L=(v.copy() for v in self.snap[self.ids[-1]])
    ops=operations(s,checks)
    c,X,B,L=advance(c,X,B,L,ops,checks)
    self.pos[e]=len(self.ids);self.ids.append(e);self.snap[e]=(c,X,B,L)
  if not self.ids:return
  c,X,B,L=self.snap[self.ids[-1]];s=last_step[3]
  p=position(s,self.l);J=jrear(s['R1'],self.l);A=J@s['P1']@J.T;U=J@X
  delta=(A+B-U-U.T);delta=(delta+delta.T)*.5
  checks['min_relative_eig']=min(checks['min_relative_eig'],float(np.linalg.eigvalsh(delta).min()))
  n=self.n;u=np.array([n[1],-n[0]])
  M=p-c;C=c-self.online;D=p-self.online
  checks['identity_max']=max(checks['identity_max'],float(np.max(abs(D-M-C))))
  row=dict(t_ns=last_t,tx=tx,anchor_ns=self.t0,frontier_x=p[0],frontier_y=p[1],origin_online_x=self.online[0],origin_online_y=self.online[1],
   origin_revised_x=c[0],origin_revised_y=c[1],normal_x=n[0],normal_y=n[1],M_lat=float(n@M),C_lat=float(n@C),total_lat=float(n@D),
   M_lon=float(u@M),C_lon=float(u@C),total_lon=float(u@D),sigma_absolute=math.sqrt(max(0,float(n@A@n))),
   sigma_relative=math.sqrt(max(0,float(n@delta@n))),cross_lat=float(n@U@n),P00_lat=float(n@B@n))
  for i,src in enumerate(SOURCES):row['C_'+src+'_lat']=float(n@L[i])
  checks['source_closure_max']=max(checks.get('source_closure_max',0.),float(np.max(abs(L.sum(axis=0)-C))))
  # First pose-matched committed transaction at each physical header.
  if matched and last_t not in self.rows:self.rows[last_t]=row
def fingerprint(P,R):return zlib.crc32(R.tobytes(),zlib.crc32(P.tobytes()))
def publications(buf):
 pubs={}
 for a,b,t,e,tx,et,kind,_ in records(buf,decode=False):
  if kind=='PUBLISH_RAW':
   m=next(records(buf,a,b))[-1];pubs[(tx,t)]=fingerprint(m['P'],m['R'])
 return pubs
def main(k):
 l=config(k);z=np.load(E.parent/"FA69_20261228"/f"{k}_A0.npz");raw=(z["h"],z["x"][:,:3],Rotation.from_quat(z["x"][:,3:7]).as_matrix());
 checks=dict(predict_max=0.,update_max=0.,step_max=0.,identity_max=0.,min_relative_eig=0.,skipped_probe=0,transactions=0)
 with open(tracefile(k),'rb') as f,mmap.mmap(f.fileno(),0,access=mmap.ACCESS_READ) as buf:
  pubs=publications(buf);wins=[Window(a,b,l,raw,pubs) for a,b in W[k]];checks['publication_markers']=len(pubs)
  for tx,steps in transactions(buf):
   checks['transactions']+=1
   for w in wins:w.process(tx,steps,ORIG[k],checks)
   if all(w.closed for w in wins):break
 rows=[]
 for (a,b),w in zip(W[k],wins):
  if not w.rows:continue
  for r in w.rows.values():rows.append(dict(case=k,start=a,end=b,**r))
 with (D/f'{k}_clone.csv').open('w',newline='') as f:
  out=csv.DictWriter(f,fieldnames=list(rows[0]));out.writeheader();out.writerows(rows)
 (D/f'{k}_checks.json').write_text(json.dumps(checks,indent=2))
 print(k,len(rows),checks,flush=True)
if __name__=='__main__':main(sys.argv[1])
