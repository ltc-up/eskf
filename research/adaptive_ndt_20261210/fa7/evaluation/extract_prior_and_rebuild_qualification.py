#!/usr/bin/env python3
"""Recover exact pre-update ESKF Prior from the archived MCAP and rebuild paired subsets."""
import csv, json, math
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

ROOT=Path('/media/ltc/新加卷/autoeagle')
ARCH=ROOT/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
E1=ROOT/'eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt'
SIMGT=ROOT/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
CHAIN=ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/seed_prior_match_gt.json'
FLAT=ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15/seed_prior_match_gt.csv'

def qpose(pos, quat): return np.asarray(pos,float), Rotation.from_quat(np.asarray(quat,float))
def readcsv(p):
    with open(p,newline='') as f:return list(csv.DictReader(f))
def stamp_ns(h): return int(h.stamp.sec)*1_000_000_000+int(h.stamp.nanosec)
def parse_vec(s): return np.fromstring(s.replace('\n',' '),sep=' ')
def errors(p,q,gp,gq):
    d=np.asarray(p)-gp; f=gq.apply([1.,0.,0.]);f[2]=0.;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0.])
    r=(gq.inv()*q).as_euler('xyz',degrees=True)
    return {'lat_m':float(d@lat),'long_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),'z_m':float(d[2]),'roll_deg':float(r[0]),'pitch_deg':float(r[1]),'yaw_deg':float(r[2])}

def extract_mcap():
    bag=E1/'output/output_0.mcap'; reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    diag_cls=get_message(types['/localization/eskf/lidar_observation']); match_cls=get_message(types['/localization/lidar_match'])
    diags={}; matches={}
    while reader.has_next():
        topic,data,_=reader.read_next()
        if topic not in ( '/localization/eskf/lidar_observation','/localization/lidar_match'):continue
        m=deserialize_message(data,diag_cls if topic.endswith('lidar_observation') else match_cls)
        if topic.endswith('lidar_observation'):
            for st in m.status:
                v={x.key:x.value for x in st.values}
                if 'raw_innovation' in v and v.get('observation_id','').isdigit():
                    key=(int(v['header_ns']),int(v['observation_id']))
                    if key in diags: raise ValueError(f'duplicate MCAP diagnostic {key}')
                    diags[key]=parse_vec(v['raw_innovation'])
        else:
            key=(stamp_ns(m.pose.header),int(m.observation_id))
            matches[key]=(np.array([m.pose.pose.pose.position.x,m.pose.pose.pose.position.y,m.pose.pose.pose.position.z]),
                          Rotation.from_quat([m.pose.pose.pose.orientation.x,m.pose.pose.pose.orientation.y,m.pose.pose.pose.orientation.z,m.pose.pose.pose.orientation.w]))
    return diags,matches

def main():
    cap=readcsv(E1/'capture/capture_index_precise.csv'); cap_by_event={int(x['event_id']):x for x in cap}; chain=json.load(open(CHAIN)); byh={int(x['header_ns']):x for x in chain['rows']}
    gt=readcsv(E1.parent/'analysis/gt_pairs.csv'); gt_by={int(x['header_ns']):x for x in gt}
    dmap,mmap=extract_mcap()
    rows=[]
    for c in cap:
        h=int(c['header_ns']); prior_candidates=[k for k in dmap if k[0]==h]
        if len(prior_candidates)!=1: raise ValueError(f'{h}: expected one exact observation id diagnostic, found {prior_candidates}')
        key=prior_candidates[0]
        if key not in mmap: raise ValueError(f'{h}: diagnostic has no exact-header/observation-id match')
        innov=dmap[key]
        if innov.shape!=(6,) or not np.isfinite(innov).all():raise ValueError(f'{h}: invalid six-vector raw innovation')
        pm,qm=mmap[key]; pp=pm-innov[:3]; qp=qm*Rotation.from_rotvec(-innov[3:])
        check=np.r_[pm-pp,(qp.inv()*qm).as_rotvec()]
        delta=float(np.max(np.abs(check-innov)))
        if delta>2e-6: raise ValueError(f'{h}: innovation reconstruction mismatch {delta}')
        base=byh[h]
        # FA6 GT is already exact-header joined. Keep a strict header check.
        src=Path(c['source_file']); mp=Path(c['map_file'])
        methods=base['methods']; scan_gt_p=np.array([float(c['match_'+k]) for k in 'xyz'])
        cap_match=Rotation.from_quat([float(c['match_q'+k]) for k in 'xyzw'])
        mcap_delta=float(np.linalg.norm(pm-scan_gt_p))
        if mcap_delta>0.02:raise ValueError(f'{h}: captured Match and MCAP LidarMatch position differ {mcap_delta}')
        gr=gt_by[h]; gp=np.array([float(gr['gt_'+k]) for k in 'xyz']); gq=Rotation.from_quat([float(gr['gt_q'+k]) for k in 'xyzw'])
        rows.append({'event_id':int(c['event_id']),'observation_id':key[1],'header_ns':h,'window':base['window'],
          'source_sha256':__import__('hashlib').sha256(src.read_bytes()).hexdigest(),'map_sha256':__import__('hashlib').sha256(mp.read_bytes()).hexdigest(),
          'seed_xyz': [float(c['seed_'+k]) for k in 'xyz'],'seed_qxyzw':[float(c['seed_q'+k]) for k in 'xyzw'],
          'match_mcap_xyz':pm.tolist(),'match_mcap_qxyzw':qm.as_quat().tolist(),'prior_xyz':pp.tolist(),'prior_qxyzw':qp.as_quat().tolist(),
          'raw_innovation':innov.tolist(),'reconstructed_innovation_max_abs_error':delta,'mcap_vs_capture_match_position_m':mcap_delta,
          'prior_errors_scan_gt':errors(pp,qp,gp,gq)})
    ARCH.mkdir(parents=True,exist_ok=True)
    (ARCH/'prior_reconstruction.json').write_text(json.dumps({'source':'E1 raw MCAP /localization/eskf/lidar_observation and /localization/lidar_match',
      'join_key':['scan header ns','observation_id'],'residual_semantics':'map_position_m,prior_body_right_attitude_rad; r_p = p_match_base - p_prior_base; r_R = Log(R_prior_base^T R_match_base)',
      'reconstruction':'p_prior_base = p_match_base - r_p; R_prior_base = R_match_base Exp(-r_R)',
      'rows':rows},indent=2,allow_nan=False)+'\n')
    # Independent validity sets: method-specific, pairwise, and strict triple intersection.
    flat=readcsv(FLAT); validity={}; method_names=sorted({x['method'] for x in flat})
    for win in sorted({int(x['window']) for x in flat}):
        wr=[x for x in flat if int(x['window'])==win]; ids={}
        for m in method_names:
            mr=[x for x in wr if x['method']==m]
            valid={int(x['event_id']) for x in mr if x['valid']=='True'}
            ids[m]=valid
        valid_by={m:sorted(v) for m,v in ids.items()}
        pair={}
        for i,a in enumerate(method_names):
            for b in method_names[i+1:]:pair[f'{a}&{b}']=sorted(ids[a]&ids[b])
        strict=ids.get('N0_replay',set())&ids.get('G1B',set())&ids.get('UDF',set())
        validity[str(win)]={'all_endpoint_event_ids':sorted({int(x['event_id']) for x in wr}),
            'method_valid_event_ids':valid_by,'pairwise_common_valid_event_ids':pair,
            'strict_NDT_G1B_UDF_common_valid_event_ids':sorted(strict)}
        # Verify pair identity for all candidate rows.
        rows_by={m:{int(x['event_id']):x for x in wr if x['method']==m} for m in method_names}
        for ev in strict:
            anchors=[rows_by[m][ev] for m in ('N0_replay','G1B','UDF')]
            for field in ('header_ns','seed_header_ns'):
                vals={a[field] for a in anchors}
                if len(vals)!=1: raise ValueError(f'identity mismatch {win}/{ev}/{field}: {vals}')
            c=cap_by_event[ev]; cache=rows_by['UDF'][ev]
            if cache.get('exact_source_match')!='True' or cache.get('exact_map_match')!='True':
                raise ValueError(f'UDF cached input hash mismatch {win}/{ev}')
            if int(c['header_ns'])!=int(anchors[0]['header_ns']): raise ValueError(f'capture header mismatch {win}/{ev}')
    (ARCH/'validity_sets.json').write_text(json.dumps(validity,indent=2)+'\n')
    print('prior rows',len(rows),'max innovation reconstruction error',max(r['reconstructed_innovation_max_abs_error'] for r in rows),'max MCAP/capture Match delta',max(r['mcap_vs_capture_match_position_m'] for r in rows))
    print('strict triples',{k:len(v['strict_NDT_G1B_UDF_common_valid_event_ids']) for k,v in validity.items()})

if __name__=='__main__':main()
