#!/usr/bin/env python3
"""Create predeclared 50 m-spaced validation-route coverage centers from map_base GT."""
import argparse,csv,json
from pathlib import Path
import numpy as np
def main():
 a=argparse.ArgumentParser();a.add_argument('--gt',type=Path,required=True);a.add_argument('--out',type=Path,required=True);a.add_argument('--interval',nargs=2,type=float,default=[316.4,395.5]);a.add_argument('--spacing-m',type=float,default=50.);a.add_argument('--include-seconds',nargs='*',type=float,default=[6.185]);x=a.parse_args()
 with x.gt.open(newline='') as f:r=list(csv.DictReader(f))
 t=np.array([int(q['header_ns']) for q in r],np.int64);p=np.array([[float(q[k]) for k in ('x','y','z')] for q in r]);t0=t[0];m=(t>=t0+int(x.interval[0]*1e9))&(t<t0+int(x.interval[1]*1e9));ti=t[m];pi=p[m];keep=[0];last=pi[0,:2]
 for i in range(1,len(pi)):
  if np.linalg.norm(pi[i,:2]-last)>=x.spacing_m:keep.append(i);last=pi[i,:2]
 if keep[-1]!=len(pi)-1:keep.append(len(pi)-1)
 centers=[pi[i].tolist() for i in keep]
 for sec in x.include_seconds:
  q=t0+int(sec*1e9);j=int(np.clip(np.searchsorted(t,q),1,len(t)-1));u=(q-t[j-1])/(t[j]-t[j-1]);centers.append((p[j-1]*(1-u)+p[j]*u).tolist())
 data={'interval_s':x.interval,'spacing_m':x.spacing_m,'centers_map_base_xyz':centers,'count':len(centers),'purpose':'crop support only; held-out scans excluded from Map-B; all align target ROIs centered at actual consumed Seed, not GT'};x.out.parent.mkdir(parents=True,exist_ok=True);x.out.write_text(json.dumps(data,indent=2)+'\n');print(json.dumps({'count':len(centers),'first':centers[0],'last':centers[-1]},indent=2))
if __name__=='__main__':main()
