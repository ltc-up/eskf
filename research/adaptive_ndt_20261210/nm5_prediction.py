#!/usr/bin/env python3
"""NM5 raw Kistler/Bosch relative-motion horizons, GT used only for evaluation."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
ROOT=Path('/home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210')
sys.path.insert(0,str(ROOT))
import nm4_relative_motion as old
import e1_geometry
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm5_accuracy_bias_2026-12-11')
H=(.1,.5,1.,2.,5.,10.)
def run():
    sensor=old.get_sensor();k=sensor['/sensor/kistler/measurement'];imu=sensor['/sensor/bosch/imu'];status=sensor['/sensor/kistler/status']
    t,p,q,speed,curv=e1_geometry.gt();rot=Slerp(t,Rotation.from_quat(q));starts=np.arange(np.ceil(max(t[0],k[0,0],imu[0,0]))+1,np.floor(min(t[-1],k[-1,0],imu[-1,0]))-10,5.)
    rows=[]
    for a in starts:
      for h in H:
        b=a+h;st=status[(status[:,0]>=a)&(status[:,0]<=b)]
        if len(st)<h*70 or np.any(st[:,1]!=0):continue
        # Vectorized midpoint quadrature; relative XY is in the starting base frame.
        tt=np.r_[np.arange(a,b,.005),b];mid=(tt[:-1]+tt[1:])*.5;dt=np.diff(tt)
        vx=np.interp(mid,k[:,0],k[:,1]);w=np.interp(mid,imu[:,0],imu[:,1]);vy=np.interp(mid,k[:,0],k[:,2])-3.157*w
        dpsi=np.cumsum(w*dt);psi=dpsi-.5*w*dt
        pred=np.array([np.sum((vx*np.cos(psi)-vy*np.sin(psi))*dt),np.sum((vx*np.sin(psi)+vy*np.cos(psi))*dt)])
        ia=np.searchsorted(t,a).clip(1,len(t)-1);ib=np.searchsorted(t,b).clip(1,len(t)-1)
        pa=np.array([np.interp(a,t,p[:,j]) for j in range(3)]);pb=np.array([np.interp(b,t,p[:,j]) for j in range(3)])
        qa=rot([a])[0];qb=rot([b])[0];truth=qa.inv().apply(pb-pa)[:2];truth_y=(qa.inv()*qb).as_euler('xyz')[2]
        err=pred-truth;forward=qa.inv().apply(np.array([np.cos(0),0,0])) if False else None
        rows.append(dict(start_s=float(a),horizon_s=h,speed_mps=float(speed[ia]),curvature_inv_m=float(curv[ia]),gt_gap_start_ms=float((t[ia]-t[ia-1])*1000),gt_gap_end_ms=float((t[ib]-t[ib-1])*1000),sensor_samples=int(len(st)),pred_xy_m=pred.tolist(),gt_xy_m=truth.tolist(),long_error_m=float(err[0]),lat_error_m=float(err[1]),xy_error_m=float(np.linalg.norm(err)),yaw_error_deg=float(np.degrees(old.wrap(float(dpsi[-1]-truth_y))))))
    summary={}
    for h in H:
      z=[r for r in rows if r['horizon_s']==h];summary[str(h)]={'n':len(z)}
      for group,select in [('all',z),('high_speed_bend',[r for r in z if r['speed_mps']>=25 and r['curvature_inv_m']>=.005]),('high_speed_straight',[r for r in z if r['speed_mps']>=25 and r['curvature_inv_m']<.005])]:
        if not select:continue
        summary[str(h)][group]={'n':len(select)}
        for field in ('xy_error_m','long_error_m','lat_error_m','yaw_error_deg'):
          v=np.array([r[field] for r in select]);summary[str(h)][group][field]={'median_abs':float(np.median(np.abs(v))),'p95_abs':float(np.percentile(np.abs(v),95)),'mean_signed':float(np.mean(v))}
    OUT.mkdir(parents=True,exist_ok=True);(OUT/'prediction_horizons.json').write_text(json.dumps({'method':'raw Kistler/Bosch midpoint integration; lever-arm correction; common GT starting frame; starts every 5 s; no LiDAR update','rows':rows,'summary':summary},indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':run()
