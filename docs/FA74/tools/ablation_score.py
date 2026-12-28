from score import *
rows=[];checks=[]
for k in ['sim_closed','fault']:
 o=O[k]
 for tag in ['A0','A1','B0','B1','C0','C1']:
  if not Path(f'{k}_{tag}_pub1.npz').exists():continue
  h,p,y,v=load(k,tag,1);t=(h-o)*1e-9
  g=interp(t,ts,gt[:,:2],.15);e=p-g
  ok=np.isfinite(e).all(1)
  for a,b in [(0,412),(78,97),(123,140.59),(192.72,199.5),(193.22,198.42),(198.445,199.5),(229.15,253.06),(378.47,411.44)]:
   m=ok&(t>=a)&(t<=b)
   if m.sum()<2:continue
   u,n=axis(np.interp(a,ts,gy));q=p[m];err=e[m];rel=q-q[0]
   rows.append(dict(case=k,arm=tag,start=a,end=b,n=m.sum(),xy_rms_mm=rms(err)*1000,
    lat_error_ptp_mm=np.ptp(err@n)*1000,lon_error_ptp_mm=np.ptp(err@u)*1000,
    net_lon_mm=rel[-1]@u*1000,gt_lon_mm=((g[m][-1]-g[m][0])@u)*1000,
    relative_lat_rms_mm=rms((rel-(g[m]-g[m][0]))@n)*1000))
  if tag=='A0':
   z=np.load(f'../FA69_20261228/{k}_A1.npz');x=np.load(f'{k}_{tag}_pub1.npz')
   checks.append(dict(case=k,identical_headers=np.array_equal(x['h'],z['h']),max_xy_diff_mm=np.max(abs(x['x'][:,:2]-z['x'][:,:2]))*1000 if len(x['h'])==len(z['h']) else ''))
save('ABLATION',rows);save('ABLATION_BASELINE_CHECK',checks)
