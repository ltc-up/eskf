#!/usr/bin/env python3
from __future__ import annotations
import argparse, json
from pathlib import Path
import yaml
TOPICS=["/clock","/initialpose3d","/sensor/bosch/imu","/sensor/kistler/measurement","/sensor/kistler/status","/vehicle/eav26_bsu/wheels_speed","/vectornav/raw/imu","/vectornav/raw/common","/vectornav/raw/attitude","/vectornav/raw/gps","/vectornav/raw/gps2","/sensor/lidar_front/points","/sensor/lidar_left/points","/sensor/lidar_right/points"]
def make_config(out,bag,eskf,end_ns,certificate,source_root,phase_root,label):
 cert=json.loads(certificate.read_text()) if certificate else None
 init_ns=1796629149193363904; start_ns=1796629144193363904
 if cert:
  init_ns=int(cert.get("source_record_ns",cert["initialization_header_ns"])); start_ns=int(cert["record_window_start_ns"])
  if end_ns is None:end_ns=int(cert["record_window_end_ns"])
 if end_ns is None or end_ns<=init_ns:raise ValueError("need an exact record endpoint after native initialization")
 out.mkdir(parents=True,exist_ok=False)
 cfg={"bag_path":str(bag),"storage_id":"mcap","clock_topic":"/clock","max_clock_record_delta_ns":5000000,"topics":TOPICS,
 "initialization":{"topic":"/initialpose3d","type":"geometry_msgs/msg/PoseWithCovarianceStamped","frame_id":"map","max_record_header_delta_ns":5000000,"max_delivery_delay_ns":20000000,"sensor_header_max_age_ns":{"/sensor/bosch/imu":50000000,"/sensor/kistler/measurement":100000000,"/sensor/kistler/status":250000000},"max_clock_header_age_ns":500000000},
 "required_sensor_topics":["/sensor/bosch/imu","/sensor/kistler/measurement","/sensor/kistler/status","/vehicle/eav26_bsu/wheels_speed"],"pre_init_warmup_ns":5000000000,
 "pre_init_min_counts":{"/sensor/bosch/imu":10,"/sensor/kistler/measurement":2,"/sensor/kistler/status":2,"/vehicle/eav26_bsu/wheels_speed":2},"headerless_sensor_topics":["/vehicle/eav26_bsu/wheels_speed"],
 "subscription_topics":["/initialpose3d","/sensor/bosch/imu","/vectornav/raw/imu","/vectornav/raw/gps","/sensor/kistler/measurement","/sensor/kistler/status","/vehicle/eav26_bsu/wheels_speed"],
 "diagnostic_source_map":{"/sensor/bosch/imu":"IMU_BOSCH","/vectornav/raw/imu":"IMU_VECTORNAV","/sensor/kistler/measurement":"KISTLER","/sensor/kistler/status":"KISTLER_STATUS","/vehicle/eav26_bsu/wheels_speed":"WHEEL"},
 "internal_topic_checks":{"/localization/ndt_pose":{"publisher":"/lidar_ndt","subscriber":"/eskf_localizer","type":"geometry_msgs/msg/PoseWithCovarianceStamped"}},
 "internal_source_min_counts":{"LIDAR":1},
 "activation_service":{"name":"/trigger_node","data":True,"timeout_s":15},
 "expected_node":"/eskf_localizer","expected_stack_nodes":["/a2rl_ahrs","/lidar_fusion_undis_node","/lidar_ndt_container"],"state_topic":"/eskf_state","diagnostics_topic":"/diagnostics",
 "qos_override_file":str(source_root/"research/replay_test_runner/sim1_qos_overrides.yaml"),"parameter_file":str(eskf),
 "trace_parameter_overrides":{"research.event_trace_path":"event_trace.csv","research.state_trace_path":"state_trace.csv","research.seed_trace_path":"seed_trace.csv"},"parameter_overrides":{"research.export_lidar_matrices":True},
 "stack_command":["/bin/bash","-lc","source /opt/ros/jazzy/setup.bash && source /home/ltc/flyagle/auto-eagle-main/install/setup.bash && source /media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa11_mapb_eskf_transfer_2026-12-16/install/setup.bash && source /media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/setup.bash && source "+str(phase_root)+"/install/ndt_overlay/setup.bash && source "+str(phase_root)+"/install/eskf_overlay/setup.bash && test \"$(ros2 pkg prefix eskf_localizer)\" = \""+str(phase_root)+"/install/eskf_overlay/eskf_localizer\" && export OMP_NUM_THREADS=4 GOMP_SPINCOUNT=100 && ros2 launch "+str(source_root/"research/adaptive_ndt_20261210/fa12r2/support/sim1_closed_loop.launch.py")+" eskf_params:=${param_file}"],
 "domain_base":188,"rate":1.0,"playback_timeout_s":900,"event_window_after_init_ns":int(end_ns-init_ns),"record_window_start_ns":start_ns,"record_window_end_ns":int(end_ns),
 "result_file":"state_trace.csv","result_columns":["px","py","pz","vx","vy","vz","qx","qy","qz","qw"],"single_run_diagnostic":False,"repeatability_tolerance":1e-6,"config_label":label}
 if cert:cfg["prepared_input_certificate"]=str(certificate)
 (out/"runner.yaml").write_text(yaml.safe_dump(cfg,sort_keys=False),encoding="utf-8")
 return cfg
def main():
 ap=argparse.ArgumentParser(); ap.add_argument("--output",type=Path,required=True);ap.add_argument("--bag",type=Path,required=True);ap.add_argument("--eskf",type=Path,required=True);ap.add_argument("--end-record-ns",type=int);ap.add_argument("--certificate",type=Path);ap.add_argument("--source-root",type=Path,required=True);ap.add_argument("--phase-root",type=Path,required=True);ap.add_argument("--label",required=True);a=ap.parse_args()
 print(json.dumps(make_config(a.output,a.bag,a.eskf,a.end_record_ns,a.certificate,a.source_root,a.phase_root,a.label),indent=2))
if __name__=="__main__":main()
