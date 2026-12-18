#!/usr/bin/env python3
"""SIM-4 bounded analysis of existing SIM-2 MCAPs; performs no replay or refusion."""
import argparse
import csv
import json
import struct
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[2]
VOLUME = Path('/media/ltc/新加卷/autoeagle')
GT_BAG = VOLUME / 'eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag'
RUNS = {
    'A': (VOLUME/'eskf_data/experiments/SIM-1/ekf_ndt_omp_full2/output', '/localization/pose_twist_fusion_filter/kinematic_state', '/localization/ndt_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', VOLUME/'eskf_data/experiments/SIM-1/ekf_ndt_omp_full2/ndt_profile'),
    'B': (VOLUME/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output', '/localization/pose_twist_fusion_filter/kinematic_state', '/localization/ndt_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', VOLUME/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/ndt_profile'),
    'C': (VOLUME/'eskf_data/experiments/SIM-2/cuda_ndt_eskf_full4/output', '/localization/pose_twist_fusion_filter/kinematic_state', '/localization/ndt_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', VOLUME/'eskf_data/experiments/SIM-2/cuda_ndt_eskf_full4/ndt_profile'),
    'D': (VOLUME/'eskf_data/experiments/SIM-2/far_lio_full1/output', '/core/state/odometry', '/sim2/far/lidar_measurement', 'nav_msgs/msg/Odometry', None),
}
R_NED_ENU = Rotation.from_matrix([[0,1,0],[1,0,0],[0,0,-1]])
R_NWU_ENU = Rotation.from_euler('z', 90, degrees=True)
LEVER = np.array([1.5,0.,0.31])


def read_topic(uri, topic, type_name):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    typ = get_message(type_name)
    out=[]
    while reader.has_next():
        name, raw, record_ns = reader.read_next()
        if name == topic:
            out.append((deserialize_message(raw, typ), record_ns))
    return out


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def pose_of(msg, type_name):
    if type_name == 'geometry_msgs/msg/PoseStamped': return msg.pose
    if type_name == 'geometry_msgs/msg/PoseWithCovarianceStamped': return msg.pose.pose
    return msg.pose.pose


def pose_arrays(messages, type_name):
    t=[]; p=[]; q=[]
    for m,_ in messages:
        po=pose_of(m,type_name)
        t.append(stamp(m)); p.append([po.position.x,po.position.y,po.position.z])
        q.append([po.orientation.x,po.orientation.y,po.orientation.z,po.orientation.w])
    order=np.argsort(t); t=np.asarray(t)[order]; p=np.asarray(p)[order]; q=np.asarray(q)[order]
    keep=np.r_[t[1:] != t[:-1], True]
    return t[keep],p[keep],q[keep]


def gt_data():
    rows=read_topic(GT_BAG,'/flyeagle/ground_truth','geometry_msgs/msg/PoseStamped')
    t,p,q=pose_arrays(rows,'geometry_msgs/msg/PoseStamped')
    r=R_NWU_ENU*Rotation.from_quat(q)
    p=R_NED_ENU.apply(p)-r.apply(LEVER)
    v=np.gradient(p[:,:2],t,axis=0); speed=np.linalg.norm(v,axis=1)
    yaw=np.unwrap(r.as_euler('xyz')[:,2]); curvature=np.abs(np.gradient(yaw,t)/np.maximum(speed,.5))
    tangent=v/np.maximum(speed[:,None],1e-9)
    stationary=speed<.2
    tangent[stationary]=r[stationary].apply([1,0,0])[:,:2]
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-9)
    return t,p,r,speed,curvature,tangent


def interp_pose(t,p,q,query,max_gap=.03):
    exact=np.searchsorted(t,query,side='left')
    if exact < len(t) and abs(t[exact]-query) < 1e-8:
        return p[exact],Rotation.from_quat(q[exact])
    i=np.searchsorted(t,query,side='right').clip(1,len(t)-1)
    if query<t[0] or query>t[-1] or t[i]-t[i-1]>max_gap: return None
    a=(query-t[i-1])/(t[i]-t[i-1])
    pos=(1-a)*p[i-1]+a*p[i]
    rot=Slerp(t[i-1:i+1],Rotation.from_quat(q[i-1:i+1]))([query])[0]
    return pos,rot


def signed_forward(t,p,q,gt_t,gt_p,gt_r,gt_tangent,time):
    est=interp_pose(t,p,q,time)
    gt=interp_pose(gt_t,gt_p,gt_r.as_quat(),time)
    if est is None or gt is None:return None
    i=np.searchsorted(gt_t,time).clip(1,len(gt_t)-1)
    tangent=gt_tangent[i]
    return float(np.dot((est[0]-gt[0])[:2],tangent))


def read_events(group):
    path=VOLUME/f'eskf_data/experiments/SIM-2/analysis/{group}_header.csv'
    with path.open() as f:return list(csv.DictReader(f))


def read_profile(path):
    if path is None:return {}
    files=list(path.glob('*.csv'))
    if not files:return {}
    out={}
    with files[0].open() as f:
        for row in csv.DictReader(f):out[int(row['sensor_stamp_ns'])]=row
    return out


def cdr_tsl(raw, definition):
    b=bytes(raw); o=4
    def align(n):
        nonlocal o; o=4+((o-4+n-1)//n)*n
    def read(fmt):
        nonlocal o
        n=struct.calcsize(fmt); align(n); v=struct.unpack_from('<'+fmt,b,o); o+=n
        return v[0] if len(v)==1 else v
    def strings():
        nonlocal o
        result=[]
        for _ in range(read('I')):
            ln=read('I'); result.append(b[o:o+ln-1].decode()); o+=ln; align(4)
        return result
    sec=read('i'); nanosec=read('I'); h=read('Q')
    if definition:
        return h,{k:strings() for k in ['bool','int8','uint8','int16','uint16','int32','uint32','int64','uint64','float32','float64']}
    values={}
    for key,fmt in [('bool','?'),('int8','b'),('uint8','B'),('int16','h'),('uint16','H'),('int32','i'),('uint32','I'),('int64','q'),('uint64','Q'),('float32','f'),('float64','d')]:
        values[key]=[read(fmt) for _ in range(read('I'))]
    return h,values


def read_far_tsl():
    uri=VOLUME/'eskf_data/experiments/SIM-2/far_lio_full1/output'
    reader=rosbag2_py.SequentialReader(); reader.open(rosbag2_py.StorageOptions(uri=str(uri),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    topics=['/debug/core/state/StateEstimation/def','/debug/core/state/StateEstimation']
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    names_by_hash={}; out=[]
    while reader.has_next():
        topic,raw,record_ns=reader.read_next()
        if topic.endswith('/def'):
            h,names_by_hash=cdr_tsl(raw,True)
        else:
            h,vals=cdr_tsl(raw,False)
            names=names_by_hash
            if h != 8487089355002484125: continue
            row=dict(zip(names['float32'],vals['float32']))
            row.update(dict(zip(names['bool'],vals['bool'])))
            row['overall_state']=vals['uint8'][0]
            row['record_ns']=record_ns
            out.append(row)
    return out


def summary(x):
    x=np.asarray(x,float);x=x[np.isfinite(x)]
    return {'n':int(len(x)),'rmse':float(np.sqrt(np.mean(x*x))),'abs_p95':float(np.percentile(np.abs(x),95)),'mean':float(np.mean(x))}


def make_parking_table(gt_t,gt_p,gt_r,speed,curvature,tangent):
    start=1796629605.383363; end=1796629616.183366
    b=read_events('B'); c=read_events('C')
    candidates=[]
    for rb in b:
        tb=float(rb['header_s'])
        if not(start<=tb<=end):continue
        rc=min(c,key=lambda x:abs(float(x['header_s'])-tb))
        if abs(float(rc['header_s'])-tb)>.003:continue
        score=(abs(float(rb['posterior_signed_long_m']))+abs(float(rc['posterior_signed_long_m'])))/2
        candidates.append((score,tb,rb,rc))
    candidates.sort(key=lambda x:x[0])
    first_t=1796629150.368613
    first_b=min(b,key=lambda x:abs(float(x['header_s'])-first_t))
    first_c=min(c,key=lambda x:abs(float(x['header_s'])-first_t))
    chosen=[('first_common_BC',((abs(float(first_b['posterior_signed_long_m']))+abs(float(first_c['posterior_signed_long_m'])))/2,first_t,first_b,first_c))]
    for tier,qs in [('low',[.05,.15]),('typical',[.45,.55]),('high',[.85,.98])]:
        for quantile in qs:
            i=round(quantile*(len(candidates)-1)); item=candidates[i]
            if all(abs(item[1]-x[1][1])>.15 for x in chosen):chosen.append((tier,item))
    rows=[]
    caches={};profiles={}
    for group,(uri,state_topic,match_topic,match_type,prof_path) in RUNS.items():
        st=pose_arrays(read_topic(uri,state_topic,'nav_msgs/msg/Odometry'),'nav_msgs/msg/Odometry')
        mt=pose_arrays(read_topic(uri,match_topic,match_type),match_type)
        caches[group]=(st,mt);profiles[group]=read_profile(prof_path)
    for tier,(score,tb,rb,rc) in chosen:
        for group,(st,mt) in caches.items():
            state_err=signed_forward(*st,gt_t,gt_p,gt_r,tangent,tb)
            times,mp,mq=mt
            im=int(np.argmin(np.abs(times-tb))); match_t=float(times[im])
            match_err=signed_forward(times,mp,mq,gt_t,gt_p,gt_r,tangent,match_t) if abs(match_t-tb)<.025 else None
            row={'tier':tier,'target_header_s':tb,'group':group,'state_forward_error_m':state_err,'match_header_s':match_t,'match_header_delta_ms':(match_t-tb)*1000,'match_forward_error_m':match_err}
            if group in ('B','C'):
                ev=rb if group=='B' else rc
                row.update({'event_id':ev['observation_id'],'prior_forward_error_m':float(ev['prior_signed_long_m']),'event_match_forward_error_m':float(ev['match_signed_long_m']),'posterior_forward_error_m':float(ev['posterior_signed_long_m']),'decision':ev['decision']})
            profile=profiles[group]
            pk=min(profile,key=lambda x:abs(x/1e9-tb)) if profile else None
            if pk is not None and abs(pk/1e9-tb)<.003:
                pr=profile[pk]
                row.update({'profile_frame_id':pr['frame_id'],'backend':pr['backend'],'seed_header_s':int(pr['seed_stamp_ns'])*1e-9,'seed_dt_ms':float(pr['seed_dt_ms']),'seed_xyz_m':[float(pr[k]) for k in ('seed_x','seed_y','seed_z')],'match_xyz_m':[float(pr[k]) for k in ('ndt_x','ndt_y','ndt_z')],'target_points':int(pr['target_points']),'target_generation_ns':int(pr['target_generation_stamp_ns']),'target_center_xyz_m':[float(pr[k]) for k in ('target_center_x','target_center_y','target_center_z')],'target_shape':pr['target_shape'],'converged':pr['converged'],'exit_reason':pr['exit_reason'],'iterations':int(pr['iterations']),'align_ms':float(pr['align_ms']),'scan_points':int(pr['raw_points'])})
                if group in ('A','B','C'):
                    seed_pos=np.array(row['seed_xyz_m']); match_pos=np.array(row['match_xyz_m'])
                    seed_rot=Rotation.from_euler('xyz',[float(pr['seed_roll']),float(pr['seed_pitch']),float(pr['seed_yaw'])])
                    row['match_minus_seed_body_xyz_m']=seed_rot.inv().apply(match_pos-seed_pos).tolist()
                    seed_t=row['seed_header_s']
                    seed_err=signed_forward([seed_t],seed_pos[None,:],seed_rot.as_quat()[None,:],gt_t,gt_p,gt_r,tangent,seed_t)
                    row['seed_forward_error_m_at_seed_header']=seed_err
                    if match_err is not None and seed_err is not None:
                        row['match_minus_seed_forward_m']=match_err-seed_err
                    if state_err is not None and seed_err is not None:
                        row['state_minus_seed_forward_m']=state_err-seed_err
                    if group in ('B','C'):
                        row['posterior_minus_prior_forward_m']=float(ev['posterior_signed_long_m'])-float(ev['prior_signed_long_m'])
                        row['posterior_minus_match_forward_m']=float(ev['posterior_signed_long_m'])-float(ev['match_signed_long_m'])
                        row['posterior_minus_seed_forward_m']=float(ev['posterior_signed_long_m'])-seed_err
            rows.append(row)
    return rows


def analyze_far_reference(gt_t,gt_p,gt_r,speed,curvature):
    tsl=read_far_tsl()
    odom_rows=read_topic(RUNS['D'][0],RUNS['D'][1],'nav_msgs/msg/Odometry')
    if len(tsl)!=len(odom_rows):raise RuntimeError(f'TSL/Odometry count mismatch: {len(tsl)} vs {len(odom_rows)}')
    ts=[]; ref_phi=[];ref_theta=[]; state_r=[];state_p=[];state_y=[]; record_dt=[]
    gicp_res_phi=[];gicp_res_theta=[];gicp_r_phi=[];gicp_r_theta=[]
    gicp_valid_orientation=[];gicp_valid_position=[];imu_valid=[]
    for v,(m,rec) in zip(tsl,odom_rows):
        ts.append(stamp(m));
        q=m.pose.pose.orientation
        er=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')
        state_r.append(er[0]);state_p.append(er[1]);state_y.append(er[2])
        ref_phi.append(float(v['ref_angles/phi']));ref_theta.append(float(v['ref_angles/theta']))
        gicp_res_phi.append(float(v.get('kalman_filter/lidar_gicp/res_phi_rad',float('nan'))))
        gicp_res_theta.append(float(v.get('kalman_filter/lidar_gicp/res_theta_rad',float('nan'))))
        gicp_r_phi.append(float(v.get('kalman_filter/lidar_gicp/R_phi_rad',float('nan'))))
        gicp_r_theta.append(float(v.get('kalman_filter/lidar_gicp/R_theta_rad',float('nan'))))
        gicp_valid_orientation.append(bool(v.get('state_machine/valid_orientation/lidar_gicp',False)))
        gicp_valid_position.append(bool(v.get('state_machine/valid_position/lidar_gicp',False)))
        imu_valid.append(bool(v.get('state_machine/valid_imu/primary',False)))
        record_dt.append((v['record_ns']-rec)*1e-9)
    ts=np.asarray(ts);ref_phi=np.asarray(ref_phi);ref_theta=np.asarray(ref_theta);state_r=np.asarray(state_r);state_p=np.asarray(state_p);state_y=np.asarray(state_y)
    gicp_res_phi=np.asarray(gicp_res_phi);gicp_res_theta=np.asarray(gicp_res_theta)
    gicp_r_phi=np.asarray(gicp_r_phi);gicp_r_theta=np.asarray(gicp_r_theta)
    gicp_valid_orientation=np.asarray(gicp_valid_orientation);gicp_valid_position=np.asarray(gicp_valid_position);imu_valid=np.asarray(imu_valid)
    # Match TSL to odometry by per-publisher sequence; both are emitted in the same timer cycle.
    gt_interp=Slerp(gt_t,gt_r)(ts)
    gt_e=gt_interp.as_euler('xyz')
    gt_i=np.searchsorted(gt_t,ts).clip(1,len(gt_t)-1)
    gs=speed[gt_i];gc=curvature[gt_i]
    mask={'all':np.ones(len(ts),bool),'static':gs<.2,'straight':(gs>=10)&(gc<.002),'high_speed_bend':(gs>=25)&(gc>=.005)}
    wrap=lambda x:np.arctan2(np.sin(x),np.cos(x))
    rp_err=wrap(ref_phi-gt_e[:,0]);tp_err=wrap(ref_theta-gt_e[:,1])
    sr_err=wrap(state_r-gt_e[:,0]);sp_err=wrap(state_p-gt_e[:,1]);sy_err=wrap(state_y-gt_e[:,2])
    csv_path=VOLUME/'eskf_data/experiments/SIM-4/far_reference_angle_cycle.csv'
    csv_path.parent.mkdir(parents=True,exist_ok=True)
    with csv_path.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['state_header_s','cycle_index','ref_roll_rad','ref_pitch_rad','gt_roll_rad','gt_pitch_rad','state_roll_rad','state_pitch_rad','state_yaw_rad','ref_roll_error_rad','ref_pitch_error_rad','state_roll_error_rad','state_pitch_error_rad','state_yaw_error_rad','gicp_res_phi_rad','gicp_res_theta_rad','gicp_R_phi','gicp_R_theta','gicp_orientation_valid','gicp_position_valid','primary_imu_valid','gt_speed_mps','gt_curvature_inv_m','overall_state','record_time_delta_s'])
        for i in range(len(ts)):w.writerow([ts[i],i,ref_phi[i],ref_theta[i],gt_e[i,0],gt_e[i,1],state_r[i],state_p[i],state_y[i],rp_err[i],tp_err[i],sr_err[i],sp_err[i],sy_err[i],gicp_res_phi[i],gicp_res_theta[i],gicp_r_phi[i],gicp_r_theta[i],gicp_valid_orientation[i],gicp_valid_position[i],imu_valid[i],gs[i],gc[i],tsl[i]['overall_state'],record_dt[i]])
    # Export the first continuous high-speed bend interval (up to 20 s) for easy plotting.
    bend=mask['high_speed_bend']
    edges=np.diff(np.r_[False,bend,False].astype(np.int8))
    runs=list(zip(np.where(edges==1)[0],np.where(edges==-1)[0]))
    eligible=[(a,b) for a,b in runs if ts[b-1]-ts[a]>=4.0]
    if not eligible: eligible=runs
    a,b=max(eligible,key=lambda ab:ts[ab[1]-1]-ts[ab[0]])
    b=min(b,a+int(20.0/np.median(np.diff(ts))))
    bend_csv=VOLUME/'eskf_data/experiments/SIM-4/far_high_speed_bend_reference_vs_state.csv'
    with bend_csv.open('w',newline='') as f:
        w=csv.writer(f)
        with csv_path.open(newline='') as full:
            reader=csv.reader(full);header=next(reader);w.writerow(header)
            for i,row in enumerate(reader):
                if a<=i<b:w.writerow(row)
    result={'samples':len(ts),'tsl_internal_header_is_zero':True,'same_cycle_join':'TSL and odometry have equal message count and are emitted sequentially by the same state node timer; paired by per-topic sequence, not observation ID','record_time_delta_s_p50_p95_max':np.percentile(record_dt,[50,95,100]).tolist(),'reference_angle_fusion':'source calls set_input_orientation(Roll=true, Pitch=true, Yaw=false) every cycle; reference handler status is ERROR for first two iterations and OK thereafter. Per-cycle final fusion mask/update decision is not logged, so actual applied update count is unknown.','gicp_validity_logged':{'orientation_fraction':float(gicp_valid_orientation.mean()),'position_fraction':float(gicp_valid_position.mean()),'primary_imu_fraction':float(imu_valid.mean())},'high_speed_bend_window':{'start_s':float(ts[a]),'end_s':float(ts[b-1]),'duration_s':float(ts[b-1]-ts[a]),'n':int(b-a),'csv':str(bend_csv)},'segments':{}}
    for label,m in mask.items():
        result['segments'][label]={'n':int(m.sum()),'duration_s':float(np.sum(m)/100.0),'ref_roll_error_rad':summary(rp_err[m]),'ref_pitch_error_rad':summary(tp_err[m]),'state_roll_error_rad':summary(sr_err[m]),'state_pitch_error_rad':summary(sp_err[m]),'state_yaw_error_rad':summary(sy_err[m]),'gicp_roll_innovation_rad':summary(gicp_res_phi[m]),'gicp_pitch_innovation_rad':summary(gicp_res_theta[m]),'gicp_orientation_valid_fraction':float(gicp_valid_orientation[m].mean()),'ref_roll_clamp_fraction':float(np.mean(np.abs(ref_phi[m])>=.5235)),'ref_pitch_clamp_fraction':float(np.mean(np.abs(ref_theta[m])>=.5235))}
    # Compare ESKF B on exactly the FAR cycle timestamps where B interpolation is valid.
    b_rows=read_topic(RUNS['B'][0],RUNS['B'][1],'nav_msgs/msg/Odometry')
    bt,bp,bq=pose_arrays(b_rows,'nav_msgs/msg/Odometry')
    b_r=[]; b_p=[]; b_y=[]; b_euler_r=[];b_euler_p=[];b_euler_y=[]; common=[]
    for i,t in enumerate(ts):
        est=interp_pose(bt,bp,bq,t,max_gap=.03)
        if est is None: continue
        be=(est[1].inv()*gt_interp[i]).as_rotvec()
        bge=est[1].as_euler('xyz')
        b_r.append(be[0]);b_p.append(be[1]);b_y.append(be[2])
        b_euler_r.append(wrap(bge[0]-gt_e[i,0]));b_euler_p.append(wrap(bge[1]-gt_e[i,1]));b_euler_y.append(wrap(bge[2]-gt_e[i,2]));common.append(i)
    common=np.asarray(common,dtype=int);b_r=np.asarray(b_r);b_p=np.asarray(b_p);b_y=np.asarray(b_y)
    b_euler_r=np.asarray(b_euler_r);b_euler_p=np.asarray(b_euler_p);b_euler_y=np.asarray(b_euler_y)
    for label,m0 in mask.items():
        take=m0[common]
        common_idx=common[take]
        result['segments'][label]['common_far_eskf_samples']=int(take.sum())
        result['segments'][label]['eskf_B_body_error_roll_rad']=summary(b_r[take])
        result['segments'][label]['eskf_B_body_error_pitch_rad']=summary(b_p[take])
        result['segments'][label]['eskf_B_body_error_yaw_rad']=summary(b_y[take])
        result['segments'][label]['eskf_B_euler_error_roll_rad']=summary(b_euler_r[take])
        result['segments'][label]['eskf_B_euler_error_pitch_rad']=summary(b_euler_p[take])
        result['segments'][label]['eskf_B_euler_error_yaw_rad']=summary(b_euler_y[take])
        result['segments'][label]['common_ref_roll_error_rad']=summary(rp_err[common_idx])
        result['segments'][label]['common_ref_pitch_error_rad']=summary(tp_err[common_idx])
        result['segments'][label]['common_far_state_roll_error_rad']=summary(sr_err[common_idx])
        result['segments'][label]['common_far_state_pitch_error_rad']=summary(sp_err[common_idx])
        result['segments'][label]['common_far_state_yaw_error_rad']=summary(sy_err[common_idx])
    # Rewrite the cycle table with ESKF B errors on the exact same FAR/GT cycle grid.
    b_by_cycle={int(i):j for j,i in enumerate(common)}
    tmp=[]
    with csv_path.open(newline='') as f:
        reader=csv.DictReader(f); old_fields=reader.fieldnames or []; tmp=list(reader)
    extra=['eskf_B_body_error_roll_rad','eskf_B_body_error_pitch_rad','eskf_B_body_error_yaw_rad','eskf_B_euler_error_roll_rad','eskf_B_euler_error_pitch_rad','eskf_B_euler_error_yaw_rad','eskf_B_common_valid']
    for i,row in enumerate(tmp):
        j=b_by_cycle.get(i)
        for key in extra: row[key]=''
        if j is not None:
            vals=[b_r[j],b_p[j],b_y[j],b_euler_r[j],b_euler_p[j],b_euler_y[j],1]
            for key,val in zip(extra,vals): row[key]=val
    with csv_path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=old_fields+extra);writer.writeheader();writer.writerows(tmp)
    with bend_csv.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=old_fields+extra);writer.writeheader();writer.writerows(tmp[a:b])
    result['reference_angle_fusion']={
        'source_path':'set_input_orientation(Roll=true, Pitch=true, Yaw=false) each cycle; handler status ERROR first two iterations then OK; OK status marks orientation input valid; fusion vector is multiplied by valid_fusion_vec before EKF update',
        'source_eligible_cycles_after_startup':max(0,len(ts)-2),
        'actual_per_cycle_numeric_update_confirmed_from_bag':None,
        'reason':'TSL does not export the synthetic reference-angle sensor residual, its active fusion-mask bit, or prior/posterior state; source establishes that it is submitted and eligible, not the realized per-cycle correction magnitude.'}
    return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--output-dir',default=str(VOLUME/'eskf_data/experiments/SIM-4'));args=ap.parse_args();out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
    gt_t,gt_p,gt_r,speed,curvature,tangent=gt_data()
    parking=make_parking_table(gt_t,gt_p,gt_r,speed,curvature,tangent)
    p=out/'parking_selected_frames.json';p.write_text(json.dumps(parking,indent=2))
    fields=sorted({k for row in parking for k in row})
    with (out/'parking_selected_frames.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(parking)
    far=analyze_far_reference(gt_t,gt_p,gt_r,speed,curvature)
    (out/'far_reference_angle_summary.json').write_text(json.dumps(far,indent=2))
    print(json.dumps({'parking_samples':len(parking),'parking_path':str(p),'far_reference':far},indent=2))

if __name__=='__main__':main()
