#!/usr/bin/env python3
"""Offline SIM-0 pairing of production EKF, ESKF M-C variants, and GT."""
import csv, hashlib, json, math, shutil
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation, Slerp

ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_p0_production_ekf_2026-12-16')
RUN=ROOT/'production_ekf_sim0_run_11/run_01'
ESKF=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/replay_runner_short_window_fix_2026-12-16')
GT_PATH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
OUT=ROOT/'production_ekf_sim0_run_11'
shutil.copy2('/tmp/fa8_ahrs_test_build/src/a2rl_ahrs/config/ahrs_param.yaml',OUT/'ahrs_test_config.yaml')
for artifact in ['native_ekf_odometry.csv','native_ekf_odometry_frames.csv',
                 'native_ekf_frame_contract.json','production_ekf_initialization_qualification.json']:
 shutil.copy2(RUN/artifact,OUT/artifact)
INIT=1796629149193363904; NDT=1796629150368613120; END=INIT+10_000_000_000
LEVER=np.array([1.465,-0.172,0.353])

def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(4*1024*1024),b''): h.update(b)
 return h.hexdigest()
def read(p):
 with open(p,newline='') as f: return list(csv.DictReader(f))
def yaw(q):
 x,y,z,w=q; return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))

class Track:
 def __init__(self,name,rows,tc,pc,qc,imu=False):
  self.name=name; self.ns=np.array([int(r[tc]) for r in rows],np.int64)
  self.t=(self.ns-INIT).astype(float)*1e-9
  self.p=np.array([[float(r[k]) for k in pc] for r in rows])
  self.q=np.array([[float(r[k]) for k in qc] for r in rows]); self.q/=np.linalg.norm(self.q,axis=1)[:,None]
  if imu: self.p-=Rotation.from_quat(self.q).apply(np.repeat(LEVER[None,:],len(rows),axis=0))
  self.s=Slerp(self.t,Rotation.from_quat(self.q))
 def at(self,ns):
  ns=np.asarray(ns,dtype=np.int64); t=(ns-INIT).astype(float)*1e-9
  if np.any(t<self.t[0]-1e-10) or np.any(t>self.t[-1]+1e-10): raise ValueError(self.name+' extrapolation')
  t=np.clip(t,self.t[0],self.t[-1]); p=np.column_stack([np.interp(t,self.t,self.p[:,i]) for i in range(3)])
  return p,self.s(t).as_quat()

def err(tr,ns,gt):
 p,q=tr.at(ns); g,gq=gt.at(ns); d=p[:,:2]-g[:,:2]
 gy=np.array([yaw(x) for x in gq]); ey=np.array([yaw(x) for x in q]); dyaw=(ey-gy+np.pi)%(2*np.pi)-np.pi
 return {'dx':d[:,0],'dy':d[:,1],'xy':np.linalg.norm(d,axis=1),
  'lat':-np.sin(gy)*d[:,0]+np.cos(gy)*d[:,1],
  'long':np.cos(gy)*d[:,0]+np.sin(gy)*d[:,1],'yaw_deg':np.rad2deg(dyaw),
  'x':p[:,0],'y':p[:,1],'gt_x':g[:,0],'gt_y':g[:,1]}
def stat(a): return {'mean':float(np.mean(a)),'p50':float(np.percentile(a,50)),'p95':float(np.percentile(a,95)),'max':float(np.max(a))}
def around(tr,t,before):
 i=np.searchsorted(tr.ns,t,side='left')-(1 if before else 0); return int(tr.ns[max(0,min(len(tr.ns)-1,int(i)))])

prod=Track('Production EKF',read(RUN/'native_ekf_odometry.csv'),'stamp_ns',['px','py','pz'],['qx','qy','qz','qw'])
gt=Track('SIM-0 GT',read(GT_PATH),'header_ns',['x','y','z'],['qx','qy','qz','qw'])
tracks={'Production EKF':prod}
for name,folder in [('ESKF M-C with LiDAR','fa8_mc_10s'),('ESKF M-C without LiDAR','fa8_mc_10s_no_lidar')]:
 tracks[name]=Track(name,read(ESKF/folder/'run_01/state_trace.csv'),'stamp_ns',['px','py','pz'],['qx','qy','qz','qw'],True)
start=max(INIT,*[int(t.ns[0]) for t in tracks.values()]); stop=min(END,*[int(t.ns[-1]) for t in tracks.values()])
grid=np.arange(start,stop+1,20_000_000,dtype=np.int64)
errors={}; paired=[]
gt_ns=gt.ns
for name,tr in tracks.items():
 e=err(tr,grid,gt); errors[name]=e
 for i,tn in enumerate(grid):
  j=np.searchsorted(gt_ns,tn); l=max(0,j-1); r=min(len(gt_ns)-1,j)
  paired.append({'model':name,'header_ns':int(tn),'elapsed_s':(int(tn)-INIT)/1e9,
   'gt_left_bracket_ns':int(tn-gt_ns[l]),'gt_right_bracket_ns':int(gt_ns[r]-tn),
   **{k:float(v[i]) for k,v in e.items()}})
with (OUT/'paired_trajectory_20ms.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(paired[0]));w.writeheader();w.writerows(paired)

native=[]; timing={}
for name,tr in tracks.items():
 e=err(tr,tr.ns,gt); left=[];right=[];nearest=[]
 for tn in tr.ns:
  j=np.searchsorted(gt_ns,tn); l=max(0,j-1);r=min(len(gt_ns)-1,j)
  left.append(int(tn-gt_ns[l]));right.append(int(gt_ns[r]-tn));nearest.append(min(abs(left[-1]),abs(right[-1])))
 timing[name]={'count':len(tr.ns),'first_header_ns':int(tr.ns[0]),'last_header_ns':int(tr.ns[-1]),
  'duration_from_init_s':float((tr.ns[-1]-INIT)/1e9),'header_minus_init_ns':{'min':int(min(tr.ns-INIT)),'max':int(max(tr.ns-INIT))},
  'nearest_raw_GT_sample_abs_delta_ns':{'p50':float(np.percentile(nearest,50)),'p95':float(np.percentile(nearest,95)),'max':int(max(nearest))},
  'GT_interpolation_bracket_width_ns_max':int(max(np.array(left)+np.array(right)))}
 for i,tn in enumerate(tr.ns):
  native.append({'model':name,'state_header_ns':int(tn),'elapsed_s':(int(tn)-INIT)/1e9,
   'gt_left_bracket_ns':left[i],'gt_right_bracket_ns':right[i],**{k:float(v[i]) for k,v in e.items()}})
with (OUT/'paired_native_header.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(native[0]));w.writeheader();w.writerows(native)

metrics={}
for name,tr in tracks.items():
 init_t=around(tr,INIT,False); pre=around(tr,NDT,True); post=around(tr,NDT,False); end=around(tr,END,True)
 ev=err(tr,np.array([init_t,pre,post,end],np.int64),gt); e=errors[name]
 metrics[name]={'initialization':{'header_ns':init_t,'delta_from_init_ns':init_t-INIT,'dx_m':float(ev['dx'][0]),'dy_m':float(ev['dy'][0]),'xy_m':float(ev['xy'][0]),'yaw_deg':float(ev['yaw_deg'][0])},
 'first_NDT_before':{'header_ns':pre,'delta_from_NDT_ns':pre-NDT,'dx_m':float(ev['dx'][1]),'dy_m':float(ev['dy'][1]),'xy_m':float(ev['xy'][1]),'lateral_m':float(ev['lat'][1]),'longitudinal_m':float(ev['long'][1]),'yaw_deg':float(ev['yaw_deg'][1])},
 'first_NDT_after':{'header_ns':post,'delta_from_NDT_ns':post-NDT,'dx_m':float(ev['dx'][2]),'dy_m':float(ev['dy'][2]),'xy_m':float(ev['xy'][2]),'lateral_m':float(ev['lat'][2]),'longitudinal_m':float(ev['long'][2]),'yaw_deg':float(ev['yaw_deg'][2])},
 'first_NDT_state_xy_change_m':float(np.linalg.norm(tr.at(np.array([post]))[0][0]-tr.at(np.array([pre]))[0][0])),
 'ten_second_endpoint':{'header_ns':end,'delta_from_10s_ns':end-END,'dx_m':float(ev['dx'][3]),'dy_m':float(ev['dy'][3]),'xy_m':float(ev['xy'][3]),'lateral_m':float(ev['lat'][3]),'longitudinal_m':float(ev['long'][3]),'yaw_deg':float(ev['yaw_deg'][3])},
 '20ms_grid':{k:stat(e[k]) for k in ['xy','dx','dy','lat','long','yaw_deg']},'native_header_timing':timing[name]}

diffs={}
for a,b in [('Production EKF','ESKF M-C with LiDAR'),('Production EKF','ESKF M-C without LiDAR'),('ESKF M-C with LiDAR','ESKF M-C without LiDAR')]:
 pa,_=tracks[a].at(grid);pb,_=tracks[b].at(grid); v=np.linalg.norm(pa[:,:2]-pb[:,:2],axis=1)
 diffs[a+' vs '+b]={'xy_m':stat(v),'max_xy_m':float(max(v)),'grid_count':len(grid)}
directions={}
keys=list(tracks)
for i,a in enumerate(keys):
 for b in keys[i+1:]:
  va=np.column_stack([errors[a]['dx'],errors[a]['dy']]);vb=np.column_stack([errors[b]['dx'],errors[b]['dy']])
  c=np.sum(va*vb,axis=1)/np.maximum(np.linalg.norm(va,axis=1)*np.linalg.norm(vb,axis=1),1e-15)
  directions[a+' vs '+b]={'xy_error_cosine_median':float(np.median(c)),'same_sign_x_fraction':float(np.mean(np.sign(va[:,0])==np.sign(vb[:,0]))),'same_sign_y_fraction':float(np.mean(np.sign(va[:,1])==np.sign(vb[:,1])))}

summary={'experiment_id':'FA8-P0 SIM-0 Production EKF static 10s','init_header_ns':INIT,'first_NDT_header_ns':NDT,'first_NDT_observation_id':41,
 'common_header_range_ns':[int(start),int(stop)],'grid_step_ns':20_000_000,'grid_count':len(grid),
 'alignment':'Physical Header timestamps. Interpolation only between bracketing real Header samples; no nearest-sample matching or extrapolation.',
 'frames':{'GT':'map/base_link','Production EKF':'map/base_link native Odometry; no lever correction','ESKF':'internal IMU-origin; shifted once to base_link using imu_bosch [1.465,-0.172,0.353] m'},
 'metrics':metrics,'same_time_state_difference':diffs,'error_direction_agreement':directions,
 'sampling_note':'Window percentiles use common 20ms time grid to avoid estimator-rate weighting; paired_native_header.csv preserves each model original Header and GT bracket support.'}
(OUT/'comparison_summary.json').write_text(json.dumps(summary,indent=2)+'\n')

fig,ax=plt.subplots(figsize=(11,5.2),layout='constrained')
colors={'Production EKF':'#d62728','ESKF M-C with LiDAR':'#1f77b4','ESKF M-C without LiDAR':'#2ca02c'}
for name,tr in tracks.items():
 e=err(tr,tr.ns,gt);ax.plot((tr.ns-INIT)/1e9,e['xy'],label=name,color=colors[name],lw=1.4)
ax.axvline((NDT-INIT)/1e9,color='black',ls='--',lw=1.2,label='First NDT Pose')
ax.set(xlabel='Seconds after initialization Header',ylabel='Absolute XY position error (m)',title='FA8-P0 SIM-0 static window: production EKF vs ESKF and GT')
ax.grid(True,alpha=.25);ax.legend();fig.savefig(OUT/'xy_error_time_series.png',dpi=180);plt.close(fig)

def f4(x):return f'{x:.4f}'
lines=['# FA8-P0 SIM-0 Production EKF 静止窗口对照','',
 '生产 EKF 原生初始化诊断通过，玩家正常完成 10 秒窗口。生产 Odometry frame 为 `map/base_link`。GT 与估计按物理 Header 插值；ESKF IMU 参考点仅转换一次。',
 '统计使用共同覆盖范围内 20 ms 网格，逐帧原生时间配对见 `paired_native_header.csv`。','',
 '| 模型 | 初始化 XY (m) | 首次 NDT 前 (m) | 首次 NDT 后 (m) | 10 s 终点 (m) | 窗口 P50 (m) | 窗口 P95 (m) |','|---|---:|---:|---:|---:|---:|---:|']
for name,m in metrics.items():
 lines.append(f"| {name} | {f4(m['initialization']['xy_m'])} | {f4(m['first_NDT_before']['xy_m'])} | {f4(m['first_NDT_after']['xy_m'])} | {f4(m['ten_second_endpoint']['xy_m'])} | {f4(m['20ms_grid']['xy']['p50'])} | {f4(m['20ms_grid']['xy']['p95'])} |")
p=metrics['Production EKF'];
lines+=['','生产 EKF 是否出现约 39 cm 偏差：**'+('是' if p['20ms_grid']['xy']['p50']>=0.30 else '否')+'**。',
 f"初始化 XY={f4(p['initialization']['xy_m'])} m；NDT 前={f4(p['first_NDT_before']['xy_m'])} m；NDT 后={f4(p['first_NDT_after']['xy_m'])} m；10 秒终点={f4(p['ten_second_endpoint']['xy_m'])} m。",
 f"首次 NDT Header={NDT}，observation_id=41；NDT 前后状态 XY 变化={f4(p['first_NDT_state_xy_change_m'])} m。",
 '','原生 Odometry、协方差、资格、时间差分布、同时间状态差和误差方向指标见伴随 CSV/JSON。','',
 'AHRS 使用隔离测试构建；测试 YAML 明确补齐 `use_sim_time=true`、`use_common_msg=false`，且只增加回调计数日志。AHRS 原生输出计数为 0，但输入回调已由运行日志直接确认，不把输出发布当作生产初始化门槛。','',
 '产物：`run_01/native_ekf_recording/`、`native_ekf_odometry.csv`、`production_ekf_initialization_qualification.json`、`paired_native_header.csv`、`paired_trajectory_20ms.csv`、`comparison_summary.json`、`xy_error_time_series.png`。']
(OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')

manifest={'experiment_id':'FA8-P0-SIM0-production-EKF-static-10s-2026-12-16','scope':'SIM-0 only; no Loop44 or other run included',
 'sources':{'prepared_SIM0_MCAP':{'path':str(ROOT/'sim0_ekf_inputs_15s_v3'),'sha256':'3140a9d78f32992c3e1019d24f6a894b4895609c5bb8224c589d91d87b17bf8d'},
 'barrier_input_MCAP':{'path':str(RUN.parent/'prepared_barrier_input'),'sha256':'f9d3f47f630297cc6a381806f2d55a30cf40bd93c7538603f3df9e1228916d08'},
 'source_merge_manifest':{'path':str(ROOT/'source_merge_manifest.json'),'sha256':sha(ROOT/'source_merge_manifest.json')},
 'GT_SIM0_map_base':{'path':str(GT_PATH),'sha256':sha(GT_PATH),'frame':'map/base_link','time':'header_ns'},
 'ESKF_M-C_with_LiDAR':{'path':str(ESKF/'fa8_mc_10s/run_01/state_trace.csv'),'sha256':sha(ESKF/'fa8_mc_10s/run_01/state_trace.csv'),'time':'state_trace stamp_ns = physical e.x.stamp_ns','lever_m':LEVER.tolist()},
 'ESKF_M-C_without_LiDAR':{'path':str(ESKF/'fa8_mc_10s_no_lidar/run_01/state_trace.csv'),'sha256':sha(ESKF/'fa8_mc_10s_no_lidar/run_01/state_trace.csv'),'time':'state_trace stamp_ns = physical e.x.stamp_ns','lever_m':LEVER.tolist()}},
 'production_capture':{'run':str(RUN),'topic':'/localization/pose_twist_fusion_filter/kinematic_state','frames':['map','base_link'],'qualification':'PASS','replay_status':'PASS','ahrs_callback_count_at_init':{'vectornav_imu':1200,'vectornav_attitude':500},'init_header_ns':INIT,'first_NDT_header_ns':NDT,'observation_id':41,'native_rows':len(prod.ns)},
 'adaptation':{'observed_AHRS_VectorNav_subscriptions':['/flyeagle/vectornav/raw/imu','/flyeagle/vectornav/raw/attitude'],'test_relay_used':False,'test_yaml_path':'/tmp/fa8_ahrs_test_build/src/a2rl_ahrs/config/ahrs_param.yaml','test_yaml_sha256':sha(Path('/tmp/fa8_ahrs_test_build/src/a2rl_ahrs/config/ahrs_param.yaml')),'test_ahrs_source_sha256':sha(Path('/tmp/fa8_ahrs_test_build/src/a2rl_ahrs/src/ahrs_node.cpp')),'actual_AHRS_callback_counts_at_init':{'vectornav_imu':1200,'vectornav_attitude':500},'note':'isolated test build with explicit use_sim_time=true,use_common_msg=false and callback-only counters; no algorithm changes'},'artifacts':{}}
for rel in ['ahrs_test_config.yaml','native_ekf_odometry.csv','native_ekf_odometry_frames.csv','native_ekf_frame_contract.json','production_ekf_initialization_qualification.json','run_01/stack.log','paired_native_header.csv','paired_trajectory_20ms.csv','comparison_summary.json','xy_error_time_series.png','REPORT.md']:
 pth=OUT/rel;manifest['artifacts'][rel]={'path':str(pth),'sha256':sha(pth),'bytes':pth.stat().st_size}
mcap=RUN/'native_ekf_recording/native_ekf_recording_0.mcap'
manifest['artifacts']['native_ekf_recording_0.mcap']={'path':str(mcap),'sha256':sha(mcap),'bytes':mcap.stat().st_size}
(OUT/'input_output_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps({'report':str(OUT/'REPORT.md'),'summary':str(OUT/'comparison_summary.json'),
 'production_init_xy_m':metrics['Production EKF']['initialization']['xy_m'],
 'production_pre_NDT_xy_m':metrics['Production EKF']['first_NDT_before']['xy_m'],
 'production_post_NDT_xy_m':metrics['Production EKF']['first_NDT_after']['xy_m'],
 'production_end_xy_m':metrics['Production EKF']['ten_second_endpoint']['xy_m'],
 'production_P50_m':metrics['Production EKF']['20ms_grid']['xy']['p50'],
 'production_P95_m':metrics['Production EKF']['20ms_grid']['xy']['p95']},indent=2))
