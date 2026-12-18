#!/usr/bin/env python3
"""Make a small derived MCAP from raw SIM-0 inputs and archived same-header NDT outputs.

Sensor messages and /clock retain the raw bag record timestamps. The archived
initialpose3d and lidar_match output topic had a 600 s record-time epoch offset;
only their bag record timestamps are aligned to their unchanged Header stamps.
Payloads are never modified.
"""
import hashlib,json,shutil
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

RAW=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag/rosbag_0.mcap')
OUTRUN=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output/output_0.mcap')
DEST=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16/motion_ablation/native_synced_inputs_fresh_start')
RAW_TOPICS=['/clock','/sensor/bosch/imu','/sensor/kistler/measurement','/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed']
OUT_TOPICS=['/initialpose3d','/localization/lidar_match']
def main():
    msgs=[]; types={}
    initial_pose_ns=None
    for path,selected,align_header in ((OUTRUN,OUT_TOPICS,True),(RAW,RAW_TOPICS,False)):
        reader=rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
        topic_types={t.name:t.type for t in reader.get_all_topics_and_types()}
        for topic in selected:
            if topic not in topic_types: raise RuntimeError(f'missing topic {topic} in {path}')
            types[topic]=topic_types[topic]
        reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
        classes={t:get_message(topic_types[t]) for t in selected}
        count=0;first=None;last=None
        while reader.has_next():
            topic,payload,record_ns=reader.read_next();stamp=int(record_ns)
            if align_header:
                m=deserialize_message(payload,classes[topic])
                h=(m.pose.header if topic=='/localization/lidar_match' else m.header).stamp
                stamp=int(h.sec)*1_000_000_000+int(h.nanosec)
                if topic=='/initialpose3d': initial_pose_ns=stamp
            else:
                # A /clock-driven estimator must receive the unchanged initial
                # pose while simulated now is inside its freshness window.
                # Start the derived bag at that Header epoch and omit older
                # raw samples; payloads of all retained records stay unchanged.
                m=deserialize_message(payload,classes[topic])
                if topic=='/clock':
                    stamp=int(m.clock.sec)*1_000_000_000+int(m.clock.nanosec)
                elif hasattr(m,'header'):
                    stamp=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
                if initial_pose_ns is not None and stamp<initial_pose_ns: continue
            msgs.append((stamp,topic,bytes(payload)));count+=1
            first=stamp if first is None else min(first,stamp);last=stamp if last is None else max(last,stamp)
        print(json.dumps({'source':str(path),'count':count,'first_record_ns':first,'last_record_ns':last}))
    if initial_pose_ns is None: raise RuntimeError('source output bag lacks initialpose3d')
    msgs.sort(key=lambda x:(x[0],x[1]))
    if DEST.exists():shutil.rmtree(DEST)
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(DEST),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    for i,(name,typ) in enumerate(types.items(),1):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i,name=name,type=typ,serialization_format='cdr',offered_qos_profiles=[]))
    for stamp,topic,payload in msgs:writer.write(topic,payload,stamp)
    del writer
    rows={}
    for stamp,topic,_ in msgs:rows[topic]=rows.get(topic,0)+1
    def sha(path):
        h=hashlib.sha256()
        with path.open('rb') as f:
            for chunk in iter(lambda:f.read(8*1024*1024),b''):h.update(chunk)
        return h.hexdigest()
    summary={'status':'PREPARED','derived_bag':str(DEST),'initialpose_header_ns':initial_pose_ns,'topic_counts':rows,'record_time_policy':{'raw_sensor_and_clock':'original payloads retained only from initialpose Header epoch onward; original simulation clock payload preserved','archived_initialpose3d_and_lidar_match':'record timestamp set to unchanged message Header only; payload unchanged'},'source_sha256':{str(p):sha(p) for p in (RAW,OUTRUN)}}
    (DEST.parent/'native_synced_inputs_manifest.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
