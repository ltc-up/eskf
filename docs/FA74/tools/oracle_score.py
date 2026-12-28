"""Compare offline GT eligibility with online eligibility, using native outputs."""
from score import *
rows=[]
for k in ('sim_closed','fault'):
 for tag,label in [('I','GT_qualified'),('C','online')]:
  for i,output in [(0,'Raw'),(1,'D')]:
   h,p,y,v=load(k,tag,i)
   t=(h-O[k])*1e-9
   g=interp(t,ts,gt[:,:2],.15)
   ang=interp(t,ts,np.unwrap(gy),.15)
   ok=np.isfinite(g).all(1)&np.isfinite(ang)
   for kind,a,b in windows(k):
    ix=np.flatnonzero(ok&(t>=a)&(t<=b))
    if len(ix)<3:continue
    u,n=axis(np.interp(a,ts,gy))
    err=p[ix]-g[ix];rel=p[ix]-p[ix[0]];gr=g[ix]-g[ix[0]]
    rows.append(dict(case=k,qualification=label,output=output,kind=kind,start=a,end=b,n=len(ix),
      xy_rms_mm=rms(err)*1000,lat_error_ptp_mm=np.ptp(err@n)*1000,
      lon_error_ptp_mm=np.ptp(err@u)*1000,net_lon_mm=rel[-1]@u*1000,
      gt_lon_mm=gr[-1]@u*1000,net_lat_mm=rel[-1]@n*1000))
save('ORACLE_COMPARISON',rows)
