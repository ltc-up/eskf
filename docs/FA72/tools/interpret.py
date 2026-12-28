"""Window endpoint truth errors, B27 response and source reference checks."""
import csv,math,collections
import numpy as np
from mcap.reader import make_reader
from clone_diag import D,E,ORIG
from measure import O,ts,gt,interp,prod,write

def cdr_odom_xy(data):
 import struct
 p=4+8
 for _ in range(2):
  p+=( -(p-4))%4;n=struct.unpack_from('<I',data,p)[0];p+=4+n
 p+=(-(p-4))%8
 return np.array(struct.unpack_from('<dd',data,p))
def main():
 sums=list(csv.DictReader(open(D/'WINDOW_DECOMPOSITION.csv')));out=[]
 for k,o in O.items():
  h,p,y,v=prod(k,27);t=(h-o)*1e-9
  refs=collections.defaultdict(list)
  with open(E/f'FA71_{k}.mcap','rb') as f:
   for _,ch,m in make_reader(f).iter_messages(topics=['/fa71/reference/gps1_antenna','/fa71/reference/lidar_cross']):
    refs[ch.topic.split('/')[-1]].append(((m.publish_time-o)*1e-9,cdr_odom_xy(m.data)))
  raw=dict(np.load(E.parent/'FA69_20261228'/f'{k}_A0.npz'))
  for row in (r for r in sums if r['case']==k):
   a,b=float(row['start']),float(row['end']);t0,t1=float(row['anchor_s']),float(row['last_s']);n=None
   # Obtain fixed normal and exact matched endpoints from clone CSV.
   with open(D/f'{k}_clone.csv') as f:
    matches=[r for r in csv.DictReader(f) if float(r['start'])==a and float(r['end'])==b]
   if not matches:continue
   first,last=matches[0],matches[-1];n=np.array([float(first['normal_x']),float(first['normal_y'])]);u=np.array([n[1],-n[0]])
   i0=np.searchsorted(raw['h'],int(first['t_ns']));i1=np.searchsorted(raw['h'],int(last['t_ns']));q=raw['x'][[i0,i1],:2]
   bp=interp(np.array([t0,t1]),t,p,.05);rr=dict(case=k,start=a,end=b,anchor_s=t0,last_s=t1,raw_lat_net_mm=float(n@(q[1]-q[0])*1000),B27_lat_net_mm=float(n@(bp[1]-bp[0])*1000),raw_lon_net_m=float(u@(q[1]-q[0])),B27_lon_net_m=float(u@(bp[1]-bp[0])))
   if k in ('sim_closed','fault'):
    g=interp(np.array([t0,t1]),ts,gt[:,:2],.15);er=q-g;be=bp-g
    rr.update(raw_entry_xy_mm=float(np.linalg.norm(er[0])*1000),raw_exit_xy_mm=float(np.linalg.norm(er[1])*1000),raw_entry_lat_mm=float(n@er[0]*1000),raw_exit_lat_mm=float(n@er[1]*1000),B27_entry_xy_mm=float(np.linalg.norm(be[0])*1000),B27_exit_xy_mm=float(np.linalg.norm(be[1])*1000))
   for name,rrs in refs.items():
    if not rrs:continue
    rt=np.array([v[0] for v in rrs]);rp=np.array([v[1] for v in rrs]);z=interp(np.array([t0,t1]),rt,rp,.3)
    if np.isfinite(z).all():rr[name+'_net_m']=float(np.linalg.norm(z[1]-z[0]));rr[name+'_lat_mm']=float(n@(z[1]-z[0])*1000)
   out.append(rr)
 write('WINDOW_REFERENCE_CHECK.csv',out)
if __name__=='__main__':main()
