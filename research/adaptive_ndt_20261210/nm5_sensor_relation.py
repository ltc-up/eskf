#!/usr/bin/env python3
"""Read-only simulation sensor-to-GT kinematic relation audit."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
R=Path('/home/ltc/flyagle/eskf_localizer/research/adaptive_ndt_20261210');sys.path.insert(0,str(R))
import nm4_relative_motion as old,e1_geometry
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm5_accuracy_bias_2026-12-11')
s=old.get_sensor();k=s['/sensor/kistler/measurement'];imu=s['/sensor/bosch/imu'];t,p,q,_,_=e1_geometry.gt()
v=np.gradient(p,t,axis=0);yaw=np.unwrap(Rotation.from_quat(q).as_euler('xyz')[:,2]);w=np.gradient(yaw,t)
def st(x):return {'median_abs':float(np.median(np.abs(x))),'p95_abs':float(np.percentile(np.abs(x),95)),'mean_signed':float(np.mean(x))}
ki=k[(k[:,0]>=t[2])&(k[:,0]<=t[-3])];ii=imu[(imu[:,0]>=t[2])&(imu[:,0]<=t[-3])]
qi=Rotation.from_quat(q);# nearest GT orientation; 100 Hz GT, Kistler nearly same rate.
ix=np.searchsorted(t,ki[:,0]).clip(1,len(t)-1);ix=np.where(np.abs(t[ix]-ki[:,0])<np.abs(t[ix-1]-ki[:,0]),ix,ix-1)
body=qi[ix].inv().apply(v[ix]);wki=np.interp(ki[:,0],ii[:,0],ii[:,1]);ex=ki[:,1]-body[:,0];ey=ki[:,2]-3.157*wki-body[:,1];ew=ii[:,1]-np.interp(ii[:,0],t,w)
z={'samples':{'kistler':len(ki),'bosch':len(ii)},'gt_sample_dt_ms_p50_p95':np.percentile(np.diff(t)*1000,[50,95]).tolist(),'kistler_header_dt_ms_p50_p95':np.percentile(np.diff(ki[:,0])*1000,[50,95]).tolist(),'bosch_header_dt_ms_p50_p95':np.percentile(np.diff(ii[:,0])*1000,[50,95]).tolist(),'kistler_vx_minus_GT_body_mps':st(ex),'kistler_vy_lever_corrected_minus_GT_body_mps':st(ey),'bosch_wz_minus_GT_yaw_derivative_radps':st(ew),'caveat':'GT finite derivative and nearest orientation; this is a relation audit, not calibrated noise identification'}
OUT.mkdir(parents=True,exist_ok=True);(OUT/'sensor_gt_relation.json').write_text(json.dumps(z,indent=2));print(json.dumps(z,indent=2))
