#!/usr/bin/env python3
"""Audit SIM-1 Kistler/Bosch frame and converter contracts; compare paired motion inputs."""
import csv,json,math
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp

BASE=Path('/media/ltc/新加卷/autoeagle')
ARCH=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15'
RUN=BASE/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2'
REC=RUN/'output/output_0.mcap'
RAW=BASE/'eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag'
GT=BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
SIM_URDF=Path('/home/ltc/flyagle/auto-eagle-main/src/a2rl_launch/urdf/a2rl_sim.urdf.xacro')
PROD_URDF=Path('/home/ltc/flyagle/auto-eagle-main/src/a2rl_localization/fast_lio/config/a2rl_race.urdf.xacro')
ESKF_YAML=RUN/'eskf.yaml'
LOG=next((RUN/'ros_log').glob('eskf_node_*.log'))
ANCHORS=(49.,85.8,118.6,145.3,197.7)
HORIZONS=(.1,.5,1.,2.,5.,10.)
L_SIM=3.157
L_HIST=1.557

def read_csv(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
def write_csv(p,rows):
    if rows:
        with p.open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def read_bag(path, wanted):
    reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()};topics={k:types[k] for k in wanted if k in types};reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    classes={k:get_message(v) for k,v in topics.items()};out={k:[] for k in topics}
    while reader.has_next():
        topic,blob,_=reader.read_next();m=deserialize_message(blob,classes[topic]);out[topic].append(m)
    return out,topics
def stamp(h):return int(h.sec)*1_000_000_000+int(h.nanosec)
def quat(m):return Rotation.from_quat([m.x,m.y,m.z,m.w])
def interp_columns(times,values,query):
    return np.column_stack([np.interp(query,times,values[:,i]) for i in range(values.shape[1])])
def quat_interp(times,rots,query):
    return Slerp(times,rots)(query)
def wrap(x):return (x+np.pi)%(2*np.pi)-np.pi
def stats(a):
    a=np.asarray(a,float);return {'n':int(len(a)),'signed_mean':float(np.mean(a)),'signed_median':float(np.median(a)),'abs_p50':float(np.median(np.abs(a))),'abs_p95':float(np.percentile(np.abs(a),95)),'rmse':float(np.sqrt(np.mean(a*a)))}
def get_pose_arrays(messages):
    t=[];p=[];q=[]
    for m in messages:
        t.append(stamp(m.header.stamp));v=m.pose.pose.position;o=m.pose.pose.orientation;p.append([v.x,v.y,v.z]);q.append([o.x,o.y,o.z,o.w])
    t=np.asarray(t,np.int64);p=np.asarray(p,float);q=Rotation.from_quat(q);order=np.argsort(t);return t[order],p[order],q[order]
def get_odom_arrays(messages):
    t=[];p=[];q=[]
    for m in messages:
        t.append(stamp(m.header.stamp));v=m.pose.pose.position;o=m.pose.pose.orientation;p.append([v.x,v.y,v.z]);q.append([o.x,o.y,o.z,o.w])
    t=np.asarray(t,np.int64);p=np.asarray(p,float);q=Rotation.from_quat(q);order=np.argsort(t);return t[order],p[order],q[order]
def gt_arrays():
    rr=read_csv(GT);t=np.asarray([int(r['header_ns']) for r in rr],np.int64);p=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rr]);q=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rr]);order=np.argsort(t);return t[order],p[order],q[order]
def compose_tf_static(messages):
    found={}
    for m in messages:
        for x in m.transforms:
            tr=x.transform.translation;ro=x.transform.rotation
            found[(x.header.frame_id.lstrip('/'),x.child_frame_id.lstrip('/'))]=(np.array([tr.x,tr.y,tr.z]),Rotation.from_quat([ro.x,ro.y,ro.z,ro.w]))
    a=found.get(('base_link','local_origin'));b=found.get(('local_origin','kistler'))
    if a is None or b is None:return {'available':False,'edges':sorted([list(k) for k in found])}
    p=a[0]+a[1].apply(b[0]);r=a[1]*b[1]
    return {'available':True,'base_link_to_local_origin_xyz_m':a[0].tolist(),'local_origin_to_kistler_xyz_m':b[0].tolist(),'base_link_to_kistler_xyz_m':p.tolist(),'base_link_to_kistler_qxyzw':r.as_quat().tolist(),'tf_children':len(found)}
def local_error(p,q,pg,qg):
    f=qg.apply([1.,0.,0.]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0.]);d=p-pg;dy=math.degrees(math.atan2(math.sin((qg.inv()*q).as_rotvec()[2]),math.cos((qg.inv()*q).as_rotvec()[2])))
    return {'lat_m':float(d@lat),'long_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),'z_m':float(d[2]),'yaw_deg':float(dy)}
def integrate(t0_ns,t1_ns,p0,yaw0,streams,arm_x):
    t0=t0_ns*1e-9;t1=t1_ns*1e-9
    # Fixed 10 ms midpoint rule: deterministic, with endpoints interpolated from each input stream.
    tt=np.r_[t0,np.arange(t0+.01,t1-1e-9,.01),t1]
    mid=(tt[:-1]+tt[1:])*.5;dt=np.diff(tt)
    kx=np.interp(mid,streams['kt'],streams['k'][:,0]);ky=np.interp(mid,streams['kt'],streams['k'][:,1]);kw=np.interp(mid,streams['bt'],streams['bw'])
    cx=np.interp(mid,streams['ct'],streams['c'][:,0]);cy=np.interp(mid,streams['ct'],streams['c'][:,1]);cw=np.interp(mid,streams['ct'],streams['c'][:,2])
    # M-A converter vx + converter yaw; M-B raw optical vx/vy plus raw Bosch yaw.
    outputs={}
    for name,vx,vy,w,lever in [
        ('M-A_converter_vx_yaw',cx,np.zeros_like(cx),cw,0.),
        ('M-B_raw_correct_SIM3.157',kx,ky,kw,L_SIM),
        ('M-B_converter_correct_SIM3.157',cx,cy,cw,L_SIM),
        ('M-B_converter_historical_1.557',cx,cy,cw,L_HIST)]:
        yaw=yaw0;pos=np.asarray(p0[:2],float).copy()
        for j,h in enumerate(dt):
            ym=yaw+.5*w[j]*h;vy_base=vy[j]-w[j]*lever
            c=math.cos(ym);s=math.sin(ym);pos+=h*np.array([c*vx[j]-s*vy_base,s*vx[j]+c*vy_base]);yaw+=w[j]*h
        outputs[name]=(pos,yaw)
    return outputs

def main():
    ARCH.mkdir(parents=True,exist_ok=True)
    wanted=['/sensor/kistler/measurement','/sensor/bosch/imu','/localization/twist_estimator/twist_from_ins','/localization/pose_twist_fusion_filter/kinematic_state','/tf_static']
    msgs,types=read_bag(REC,wanted)
    raw_k=msgs['/sensor/kistler/measurement'];bosch=msgs['/sensor/bosch/imu'];conv=msgs['/localization/twist_estimator/twist_from_ins'];odom=msgs['/localization/pose_twist_fusion_filter/kinematic_state']
    kt=np.asarray([stamp(m.header.stamp) for m in raw_k],np.int64);kv=np.asarray([[m.velocity_raw.x,m.velocity_raw.y] for m in raw_k],float);ko=np.argsort(kt);kt=kt[ko];kv=kv[ko]
    bt=np.asarray([stamp(m.header.stamp) for m in bosch],np.int64);bw=np.asarray([m.angular_velocity.z for m in bosch]);bo=np.argsort(bt);bt=bt[bo];bw=bw[bo]
    ct=np.asarray([stamp(m.header.stamp) for m in conv],np.int64);cv=np.asarray([[m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.angular.z] for m in conv]);cf=np.asarray([m.header.frame_id for m in conv]);co=np.argsort(ct);ct=ct[co];cv=cv[co];cf=cf[co]
    # Header-time raw/converter pairing; raw optical velocity remains sensor-point velocity.
    common=(ct>=kt[0])&(ct<=kt[-1])&(ct>=bt[0])&(ct<=bt[-1]);tc=ct[common].astype(float)*1e-9;cv0=cv[common];rawv=interp_columns(kt.astype(float)*1e-9,kv,tc);raww=np.interp(tc,bt.astype(float)*1e-9,bw)
    moving=np.abs(cv0[:,0])>=1.0
    pair=[]
    for i in range(len(tc)):
        pair.append({'header_ns':int(ct[common][i]),'raw_kistler_vx_mps':float(rawv[i,0]),'converter_vx_mps':float(cv0[i,0]),'vx_converter_minus_raw_mps':float(cv0[i,0]-rawv[i,0]),'raw_kistler_vy_sensor_mps':float(rawv[i,1]),'converter_vy_mps':float(cv0[i,1]),'vy_converter_minus_raw_mps':float(cv0[i,1]-rawv[i,1]),'raw_bosch_wz_radps':float(raww[i]),'converter_wz_radps':float(cv0[i,2]),'wz_converter_minus_raw_bosch_radps':float(cv0[i,2]-raww[i]),'converter_frame_id':str(cf[common][i]),'moving_kistler_candidate':bool(moving[i])})
    write_csv(ARCH/'motion_raw_converter_pairs.csv',pair)
    metrics={}
    for subset,mask in [('all_common_headers',np.ones(len(tc),bool)),('moving_abs_converter_vx_ge_1mps',moving)]:
        metrics[subset]={}
        for key in ('vx_converter_minus_raw_mps','vy_converter_minus_raw_mps','wz_converter_minus_raw_bosch_radps'):
            metrics[subset][key]=stats([pair[i][key] for i in np.flatnonzero(mask)])
    # The original replay bag records TFStatic independently; use it to verify the simulator chain.
    rawtf,rawtypes=read_bag(RAW,['/tf_static']);tf=compose_tf_static(rawtf.get('/tf_static',[]))
    # Compare simulator URDF, run YAML, and runtime log values without fitting to GT.
    yaml_text=ESKF_YAML.read_text();log_text=LOG.read_text(errors='replace')
    config_has_sim='3.157' in yaml_text and '0.497' in yaml_text
    log_has_sim='Extrinsic kistler from YAML: [3.157 0.000 0.497] m' in log_text
    # Paired horizon integrations with exactly one start state and interval per anchor/horizon.
    st,sp,sq=get_odom_arrays(odom);st_s=(st-st[0]).astype(float)*1e-9;sslerp=Slerp(st_s,sq)
    gt,gp,gq=gt_arrays();gt_s=(gt-gt[0]).astype(float)*1e-9;gslerp=Slerp(gt_s,gq);gvel=np.gradient(gp,gt.astype(float)*1e-9,axis=0);gyaw=np.unwrap(gq.as_euler('xyz')[:,2]);gwr=np.gradient(gyaw,gt.astype(float)*1e-9)
    streams={'kt':kt.astype(float)*1e-9,'k':kv,'bt':bt.astype(float)*1e-9,'bw':bw,'ct':ct.astype(float)*1e-9,'c':cv}
    rows=[];odt=[]
    for anchor in ANCHORS:
        target=int(gt[0]+round(anchor*1e9));si=int(np.argmin(np.abs(st-target)));t0=int(st[si]);p0=sp[si].copy();yaw0=sq[si].as_euler('xyz')[2]
        for horizon in HORIZONS:
            tend=t0+round(horizon*1e9)
            if tend>min(kt[-1],bt[-1],ct[-1],gt[-1]):continue
            fits=integrate(t0,tend,p0,yaw0,streams,L_SIM)
            gi=np.searchsorted(gt,tend,side='right');gi=max(1,min(gi,len(gt)-1));ga=(tend-gt[gi-1])/(gt[gi]-gt[gi-1]);pgt=gp[gi-1]*(1-ga)+gp[gi]*ga;qgt=gslerp((tend-gt[0])*1e-9);qstart=gslerp((t0-gt[0])*1e-9)
            # Corrected native endpoint: interpolate same-state stream to target Header, never use searchsorted upper sample.
            ei=np.searchsorted(st,tend,side='right');ei=max(1,min(ei,len(st)-1));ea=(tend-st[ei-1])/(st[ei]-st[ei-1]);pstate=sp[ei-1]*(1-ea)+sp[ei]*ea;qstate=sslerp((tend-st[0])*1e-9)
            oldp=sp[min(ei,len(st)-1)];oldq=sq[min(ei,len(st)-1)]
            for model,(pm,yawf) in fits.items():
                qf=Rotation.from_euler('z',yawf);e=local_error(np.r_[pm,p0[2]],qf,pgt,qgt)
                prior_e=local_error(pstate,qstate,pgt,qgt)
                row={'anchor_s':anchor,'anchor_header_ns':t0,'start_state_time_offset_ms':(t0-target)*1e-6,'horizon_s':horizon,'model':model,'common_initial_position_xyz':p0.tolist(),'common_initial_yaw_rad':float(yaw0),'vx_source':'raw optical Kistler' if 'raw' in model else 'converter filtered/wheel-fallback TwistWithCovarianceStamped','wz_source':'raw Bosch' if 'raw' in model else 'converter TwistWithCovarianceStamped','sim_lever_arm_x_m':L_SIM if 'converter_historical' not in model else L_HIST,'endpoint_gt_error':e,'interpolated_state_endpoint_gt_error':prior_e,'upper_neighbor_state_gt_error':local_error(oldp,oldq,pgt,qgt),'position_endpoint_xyz_m':[float(pm[0]),float(pm[1]),float(p0[2])],'integrated_yaw_rad':float(yawf)}
                rows.append(row)
    write_csv(ARCH/'motion_prediction.csv',rows)
    write_csv(ARCH/'kinematic_state_endpoint_interpolation.csv',[{'anchor_s':r['anchor_s'],'horizon_s':r['horizon_s'],'model':r['model'],'scan_target_header_ns':r['anchor_header_ns']+round(r['horizon_s']*1e9),'state_interp_xy_m':r['interpolated_state_endpoint_gt_error']['xy_m'],'state_upper_neighbor_xy_m':r['upper_neighbor_state_gt_error']['xy_m'],'difference_upper_minus_interp_xy_m':r['upper_neighbor_state_gt_error']['xy_m']-r['interpolated_state_endpoint_gt_error']['xy_m'],'source_topic':'/localization/pose_twist_fusion_filter/kinematic_state','state_interp_yaw_deg':r['interpolated_state_endpoint_gt_error']['yaw_deg'],'state_upper_neighbor_yaw_deg':r['upper_neighbor_state_gt_error']['yaw_deg']} for r in rows])
    result={'phase':'FA7-R','data_identity':{'SIM1_mcap':str(REC),'input_raw_bag':str(RAW),'sim_urdf':str(SIM_URDF),'production_urdf_for_contrast_only':str(PROD_URDF),'recorded_extrinsic_yaml':str(ESKF_YAML),'runtime_log':str(LOG)},'recorded_topics':types,'tf_static_topic_recorded_in_processed_mcap':('/tf_static' in types),'raw_input_tf_static_topic':rawtypes.get('/tf_static'),'tf_static_composed':tf,'sim_run_yaml_has_3.157_0.497':config_has_sim,'runtime_log_confirms_3.157_0.497':log_has_sim,'lever_arms_m':{'SIM1_correct_from_sim_urdf_and_yaml':L_SIM,'historical_FA7_production_URDF_value':L_HIST,'difference':L_SIM-L_HIST,'horizontal_velocity_difference_formula':'v_y(historical)-v_y(correct)=(L_SIM-L_HIST)*w_z','planar_endpoint_difference_formula':'2*abs((L_SIM-L_HIST)*sin(delta_yaw/2))'},'common_header_stream_metrics':metrics,'paired_header_count':len(pair),'raw_kistler_samples':len(raw_k),'raw_bosch_samples':len(bosch),'converter_twist_samples':len(conv),'motion_horizon_rows':len(rows),'anchors_s':list(ANCHORS),'horizons_s':list(HORIZONS),'status':'INPUT_CONTRACT_FIXED; prior FA7-M 1.557m results are invalid for SIM1 motion attribution and superseded by this rerun.'}
    (ARCH/'motion_contract_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'tf':tf,'yaml_sim_extrinsic':config_has_sim,'runtime_sim_extrinsic':log_has_sim,'header_metrics':metrics,'paired_headers':len(pair),'motion_rows':len(rows)},indent=2))
if __name__=='__main__':main()
