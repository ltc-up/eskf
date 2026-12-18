#!/usr/bin/env python3
"""Join only the static SIM-0 window with archived SIM-0 NDT Pose messages."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


BASE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/motion_ablation/native_synced_inputs')
RAW = Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
NDT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
OUT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_p0_production_ekf_2026-12-16/sim0_ekf_inputs_15s_v3')
INIT = 1_796_629_149_193_363_904
START, END = INIT - 5_000_000_000, INIT + 10_000_000_000
RAW_EXTRA = {
    '/vehicle/eav26_bsu/psa_status',
    '/flyeagle/vectornav/raw/imu',
    '/flyeagle/vectornav/raw/attitude',
    '/flyeagle/vectornav/raw/common',
    '/flyeagle/vectornav/raw/gps',
    '/flyeagle/vectornav/raw/gps2',
}
NDT_TOPICS = {'/localization/ndt_pose'}


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(8 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def bag_digest(path: Path) -> str:
    files = sorted(path.glob('*.mcap'))
    h = hashlib.sha256()
    for f in files:
        h.update(f.name.encode())
        h.update(bytes.fromhex(digest(f)))
    return h.hexdigest()


def read_rows(path: Path, selected: set[str], stamp_filter: bool = True):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {m.name: m for m in reader.get_all_topics_and_types()}
    missing = selected - types.keys()
    if missing:
        raise RuntimeError(f'{path} missing topics: {sorted(missing)}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=sorted(selected)))
    rows = []
    while reader.has_next():
        topic, payload, record = reader.read_next()
        record = int(record)
        if stamp_filter and not START <= record <= END:
            continue
        rows.append((record, topic, bytes(payload), types[topic]))
    return rows


def header_ns(topic: str, payload: bytes, meta):
    cls = get_message(meta.type)
    msg = deserialize_message(payload, cls)
    h = msg.pose.header if topic.endswith('lidar_match') else msg.header
    return int(h.stamp.sec) * 1_000_000_000 + int(h.stamp.nanosec)


def main():
    if OUT.exists():
        raise RuntimeError(f'refusing to overwrite {OUT}')
    OUT.parent.mkdir(parents=True, exist_ok=True)
    base_rows = read_rows(BASE, set(['/clock', '/initialpose3d', '/sensor/bosch/imu',
        '/sensor/kistler/measurement', '/sensor/kistler/status',
        '/vehicle/eav26_bsu/wheels_speed', '/localization/lidar_match']))
    raw_rows = read_rows(RAW, RAW_EXTRA)
    ndt_rows = read_rows(NDT, NDT_TOPICS, stamp_filter=False)
    ndt_rows = [r for r in ndt_rows if START <= header_ns(r[1], r[2], r[3]) <= END]

    base_meta = {}
    for src in (BASE, RAW, NDT):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(src), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        base_meta.update({m.name: m for m in reader.get_all_topics_and_types()})
    required = {'/clock', '/initialpose3d', '/sensor/bosch/imu', '/sensor/kistler/measurement',
                '/sensor/kistler/status', '/vehicle/eav26_bsu/wheels_speed',
                '/localization/lidar_match', '/localization/ndt_pose'} | RAW_EXTRA
    if not required.issubset(base_meta):
        raise RuntimeError(f'topic metadata lacks {sorted(required-set(base_meta))}')

    # Both NDT products are physical-event indexed; verify all matching headers and poses.
    match_rows = [r for r in base_rows if r[1] == '/localization/lidar_match']
    match_meta = base_meta['/localization/lidar_match']
    pose_meta = base_meta['/localization/ndt_pose']
    matches = {header_ns(t, p, match_meta): p for _, t, p, _ in match_rows}
    poses = {header_ns(t, p, pose_meta): p for _, t, p, _ in ndt_rows}
    if set(matches) != set(poses):
        raise RuntimeError(f'NDT header identity mismatch match={len(matches)} pose={len(poses)}')
    from geometry_msgs.msg import PoseWithCovarianceStamped
    pose_deltas = []
    for stamp, match_payload in matches.items():
        m = deserialize_message(match_payload, get_message(match_meta.type))
        p = deserialize_message(poses[stamp], PoseWithCovarianceStamped)
        mp, pp = m.pose.pose.pose, p.pose.pose
        vals_m = [mp.position.x, mp.position.y, mp.position.z,
                  mp.orientation.x, mp.orientation.y, mp.orientation.z, mp.orientation.w]
        vals_p = [pp.position.x, pp.position.y, pp.position.z,
                  pp.orientation.x, pp.orientation.y, pp.orientation.z, pp.orientation.w]
        pose_deltas.append(max(abs(a-b) for a,b in zip(vals_m, vals_p)))
    if max(pose_deltas, default=float('inf')) != 0.0:
        raise RuntimeError(f'NDT pose payloads differ: max component delta {max(pose_deltas)}')
    from rclpy.serialization import deserialize_message as deserialize_match
    match_cls=get_message(match_meta.type)
    first_match=deserialize_match(matches[min(matches)],match_cls)

    # Match the unified runner's init barrier: it moves the init event to the
    # second recorded clock tick at/after its Header. Keep any raw measurement
    # whose physical Header is newer than init after that init record, so it
    # cannot be delivered as pre-init history. Headers and payloads stay exact.
    from rosgraph_msgs.msg import Clock
    clock_cls=get_message(base_meta['/clock'].type)
    eligible=[]
    for rec,topic,payload,meta in base_rows:
        if topic!='/clock' or rec<INIT: continue
        msg=deserialize_message(payload,clock_cls)
        c=int(msg.clock.sec)*1_000_000_000+int(msg.clock.nanosec)
        if c>=INIT: eligible.append((rec,c))
    eligible.sort()
    if len(eligible)<2: raise RuntimeError('two source clock ticks needed after original init time')
    init_delivery_record=eligible[1][0]
    record_adjustments=[]
    raw_fixed=[]
    for rec,topic,payload,meta in raw_rows:
        h=header_ns(topic,payload,meta)
        if h > INIT and rec <= init_delivery_record:
            record_adjustments.append({'topic':topic,'original_record_ns':rec,
                                       'header_ns':h,'adjusted_record_ns':init_delivery_record+1,
                                       'delta_ns':init_delivery_record+1-rec})
            rec=init_delivery_record+1
        raw_fixed.append((rec,topic,payload,meta))
    raw_rows=raw_fixed

    rows = []
    rows.extend((rec, 0, topic, payload, meta) for rec, topic, payload, meta in base_rows)
    rows.extend((rec, 1, topic, payload, meta) for rec, topic, payload, meta in raw_rows)
    rows.extend((header_ns(topic, payload, meta), 2, topic, payload, meta)
                for _, topic, payload, meta in ndt_rows)
    rows.sort(key=lambda r: (r[0], r[1], r[2]))
    if sum(1 for _, _, t, _, _ in rows if t == '/initialpose3d') != 1:
        raise RuntimeError('expected exactly one unchanged initial pose event')

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(OUT), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    for i, topic in enumerate(sorted(required), 1):
        meta = base_meta[topic]
        writer.create_topic(rosbag2_py.TopicMetadata(id=i, name=topic, type=meta.type,
            serialization_format=meta.serialization_format,
            offered_qos_profiles=getattr(meta, 'offered_qos_profiles', [])))
    for rec, _, topic, payload, _ in rows:
        writer.write(topic, payload, int(rec))
    del writer

    report = {
        'status': 'PREPARED', 'source': 'SIM-0 raw + SIM-0-derived NDT output only',
        'sources': {
            str(BASE): bag_digest(BASE), str(RAW): bag_digest(RAW), str(NDT): bag_digest(NDT)},
        'output': str(OUT), 'output_sha256': bag_digest(OUT),
        'window_record_ns': [START, END], 'init_header_ns': INIT,
        'init_payload_sha256': hashlib.sha256(next(p for _,t,p,_ in base_rows if t=='/initialpose3d')).hexdigest(),
        'records_by_topic': {t: sum(1 for _,_,u,_,_ in rows if u==t) for t in sorted(required)},
        'ndt_match_and_pose': {'paired_headers': len(matches), 'first_header_ns': min(matches),
            'last_header_ns': max(matches), 'observation_id_retained_in_match': True,
            'first_observation_id': int(first_match.observation_id),
            'max_pose_component_delta': max(pose_deltas, default=0.0),
            'ndt_pose_payload_sha256_by_header': hashlib.sha256(b''.join(poses[t] for t in sorted(poses))).hexdigest(),
            'match_payload_sha256_by_header': hashlib.sha256(b''.join(matches[t] for t in sorted(matches))).hexdigest()},
        'record_time_policy': 'raw SIM-0 sensor record times preserved except post-init-Header messages that otherwise sort before the unified runner init delivery record; those record times move to immediately after the init delivery record. Existing SIM-0 lidar_match records retained; archived NDT Pose records use their unchanged physical Header for merged ordering. All CDR payloads unchanged.',
        'runner_init_delivery_record_ns': init_delivery_record,
        'boundary_record_adjustments': record_adjustments,
        'no_ndt_recomputation': True,
    }
    (OUT.parent / 'source_merge_manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
