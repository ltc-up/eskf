"""Production EKF qualification adapter for the existing replay_test_runner.

The runner still owns source preflight, barrier-bag preparation, play_next,
recorded-clock control, QoS publisher checks, process cleanup and manifests.
This class supplies only the production EKF node, diagnostic, service and
native-Odometry gates in place of the ESKF-specific gate.
"""
from __future__ import annotations

import csv
import json
import math
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from vectornav_msgs.msg import AttitudeGroup, ImuGroup
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool


def ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class ProductionEKFReplayCoordinator:
    def __init__(self, config, run_dir, domain_id, bag_audit, stack_log):
        self.rclpy = rclpy
        self.config, self.run_dir, self.domain_id = config, run_dir, domain_id
        self.audit, self.event_log = bag_audit, stack_log
        self.init_header = int(bag_audit['init']['header_ns'])
        rclpy.init(args=None)
        self.node = Node('production_ekf_replay_adapter')
        self.clock_ns = self.clock_first_ns = None
        self.clock_count = self.clock_backwards = 0
        self.diag = {}
        self.diag_rows = []
        self.odom_rows = []
        self.odom_messages = []
        self.ahrs_output_count = 0
        self.ahrs_output_headers = []
        self.vectornav_imu_count = 0
        self.vectornav_attitude_count = 0
        self.first_ndt_header_ns, self.first_ndt_observation_id = self._first_ndt_event()
        self.clock_sub = self.node.create_subscription(Clock, '/clock', self._clock_cb, 100)
        self.odom_sub = self.node.create_subscription(
            Odometry, config['state_topic'], self._odom_cb, 100)
        self.diag_sub = self.node.create_subscription(
            DiagnosticArray, config['diagnostics_topic'], self._diag_cb, 100)
        self.ahrs_sub = self.node.create_subscription(
            Imu, '/a2rl_localization/ahrs', self._ahrs_cb, qos_profile_sensor_data)
        self.vn_imu_sub = self.node.create_subscription(
            ImuGroup, '/flyeagle/vectornav/raw/imu', self._vn_imu_cb,
            qos_profile_sensor_data)
        self.vn_attitude_sub = self.node.create_subscription(
            AttitudeGroup, '/flyeagle/vectornav/raw/attitude', self._vn_attitude_cb,
            qos_profile_sensor_data)
        from rosbag2_interfaces.srv import PlayNext, TogglePaused, IsPaused
        self.play_next = self.node.create_client(PlayNext, '/rosbag2_player/play_next')
        self.toggle = self.node.create_client(TogglePaused, '/rosbag2_player/toggle_paused')
        self.is_paused = self.node.create_client(IsPaused, '/rosbag2_player/is_paused')
        self._PlayNext, self._TogglePaused, self._IsPaused = PlayNext, TogglePaused, IsPaused
        self.parameters = {name: AsyncParameterClient(self.node, name)
                           for name in ('/ekf_localizer', '/ekf_converter', '/a2rl_ahrs')}
        self.activate = self.node.create_client(SetBool, config.get('production_ekf_service', '/trigger_node'))

    def _first_ndt_event(self):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        bag = self.config['bag_path']
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        types = {m.name: m.type for m in reader.get_all_topics_and_types()}
        cls = get_message(types['/localization/lidar_match'])
        reader.set_filter(rosbag2_py.StorageFilter(topics=['/localization/lidar_match']))
        found = []
        while reader.has_next():
            _, payload, _ = reader.read_next()
            msg = deserialize_message(payload, cls)
            found.append((ns(msg.pose.header.stamp), int(msg.observation_id)))
        if not found:
            raise RuntimeError('prepared SIM-0 input contains no NDT Match event')
        return min(found)

    def _clock_cb(self, msg):
        value = ns(msg.clock)
        if self.clock_first_ns is None:
            self.clock_first_ns = value
        if self.clock_ns is not None and value < self.clock_ns:
            self.clock_backwards += 1
        self.clock_ns = value
        self.clock_count += 1

    def _odom_cb(self, msg):
        stamp = ns(msg.header.stamp)
        p, q, v, w = msg.pose.pose, msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
        row = {'stamp_ns': stamp, 'frame_id': msg.header.frame_id,
               'child_frame_id': msg.child_frame_id,
               'ros_clock_ns_at_receive': self.clock_ns,
               'header_minus_clock_ns': (stamp-self.clock_ns if self.clock_ns is not None else None),
               'px': p.position.x, 'py': p.position.y, 'pz': p.position.z,
               'qx': q.x, 'qy': q.y, 'qz': q.z, 'qw': q.w,
               'vx': v.x, 'vy': v.y, 'vz': v.z, 'wx': w.x, 'wy': w.y, 'wz': w.z}
        for i, value in enumerate(msg.pose.covariance): row[f'pcov_{i}'] = value
        for i, value in enumerate(msg.twist.covariance): row[f'tcov_{i}'] = value
        self.odom_rows.append(row)
        self.odom_messages.append(msg)

    def _diag_cb(self, msg):
        for status in msg.status:
            values = {item.key: item.value for item in status.values}
            raw_level=status.level
            level=(int.from_bytes(raw_level,'little') if isinstance(raw_level,(bytes,bytearray))
                   else int(raw_level))
            self.diag[status.name] = {'values': values, 'level': level,
                                      'message': status.message}
            self.diag_rows.append({'stamp_ns': ns(msg.header.stamp), 'name': status.name,
                'level': level, 'message': status.message,
                'values_json': json.dumps(values, sort_keys=True)})

    def _ahrs_cb(self, msg):
        self.ahrs_output_count += 1
        self.ahrs_output_headers.append(ns(msg.header.stamp))

    def _vn_imu_cb(self, msg):
        self.vectornav_imu_count += 1

    def _vn_attitude_cb(self, msg):
        self.vectornav_attitude_count += 1

    @staticmethod
    def _spin_until(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate(): return
        detail = ''
        if hasattr(self, '_missing_subscriptions'):
            detail = f'; missing production endpoints={self._missing_subscriptions}'
        if hasattr(self, '_names'):
            detail += f'; discovered nodes={sorted(self._names())}'
        if hasattr(self, '_endpoints'):
            topics=['/vectornav/raw/common','/flyeagle/vectornav/raw/common']
            detail += '; common endpoints=' + repr({t:{'subs':[(e.node_name,e.node_namespace,str(e.topic_type),str(e.qos_profile.reliability),str(e.qos_profile.durability)) for e in self._endpoints(t)],'pubs':[(e.node_name,e.node_namespace,str(e.topic_type),str(e.qos_profile.reliability),str(e.qos_profile.durability)) for e in self._endpoints(t,True)]} for t in topics})
            detail += '; ahrs subscriptions=' + repr([(t,e.topic_type,str(e.qos_profile.reliability),str(e.qos_profile.durability)) for t,_ in self.node.get_topic_names_and_types() for e in self._node_subscriptions(t,'/a2rl_ahrs')])
            detail += '; converter publishers=' + repr([(t,e.topic_type) for t,_ in self.node.get_topic_names_and_types() for e in self._endpoints(t,True) if e.node_name=='ekf_converter'])
        raise RuntimeError(f'timed out waiting for {what}{detail}')

    def spin_until(self, predicate, timeout, what):
        return self._spin_until(self, predicate, timeout, what)

    def _call(self, client, request, timeout, name):
        self.spin_until(client.service_is_ready, timeout, f'service {name}')
        future = client.call_async(request)
        self.spin_until(future.done, timeout, f'service response {name}')
        response = future.result()
        if response is None: raise RuntimeError(f'service {name} returned no response')
        return response

    def _names(self):
        return {f'{namespace.rstrip("/")}/{name}' if namespace != '/' else f'/{name}'
                for name, namespace in self.node.get_node_names_and_namespaces()}

    def _endpoints(self, topic, publisher=False):
        fn = self.node.get_publishers_info_by_topic if publisher else self.node.get_subscriptions_info_by_topic
        return list(fn(topic))

    def _node_subscriptions(self, topic, node_name):
        return [ep for ep in self._endpoints(topic)
                if f'{ep.node_namespace.rstrip("/")}/{ep.node_name}' == node_name]

    def _subscriptions_visible(self):
        req = {
            '/initialpose3d': ['/ekf_localizer'],
            '/sensor/bosch/imu': ['/ekf_converter', '/a2rl_ahrs'],
            '/sensor/kistler/measurement': ['/ekf_converter'],
            '/sensor/kistler/status': ['/ekf_converter'],
            '/vehicle/eav26_bsu/wheels_speed': ['/ekf_converter'],
            '/vehicle/eav26_bsu/psa_status': ['/ekf_converter'],
            '/flyeagle/vectornav/raw/imu': ['/ekf_converter', '/a2rl_ahrs'],
            '/flyeagle/vectornav/raw/attitude': ['/ekf_converter', '/a2rl_ahrs'],
            '/flyeagle/vectornav/raw/gps': ['/ekf_converter'],
            '/flyeagle/vectornav/raw/gps2': ['/ekf_converter'],
            '/localization/ndt_pose': ['/ekf_localizer', '/ekf_converter'],
            '/localization/twist_estimator/twist_from_ins': ['/ekf_localizer'],
            '/a2rl_localization/ahrs': ['/ekf_converter'],
        }
        self._required_subscriptions = req
        names = self._names()
        self._missing_subscriptions = [
            f'{node} <- {topic}' for topic, nodes in req.items() for node in nodes
            if node in names and not self._node_subscriptions(topic, node)]
        # Discovery is complete only after all production processes appear and
        # each active input contract endpoint is visible in DDS graph.
        return ({'/ekf_localizer', '/ekf_converter', '/a2rl_ahrs'} <= names
                and not self._missing_subscriptions)

    def _check_subscriptions(self):
        import yaml
        from replay_test_runner import qos_label, _check_qos_compatible
        overrides = yaml.safe_load(Path(self.config['qos_override_file']).read_text())
        req = {
            '/initialpose3d': ['/ekf_localizer'],
            '/sensor/bosch/imu': ['/ekf_converter', '/a2rl_ahrs'],
            '/sensor/kistler/measurement': ['/ekf_converter'],
            '/sensor/kistler/status': ['/ekf_converter'],
            '/vehicle/eav26_bsu/wheels_speed': ['/ekf_converter'],
            '/vehicle/eav26_bsu/psa_status': ['/ekf_converter'],
            '/flyeagle/vectornav/raw/imu': ['/ekf_converter', '/a2rl_ahrs'],
            '/flyeagle/vectornav/raw/attitude': ['/ekf_converter', '/a2rl_ahrs'],
            '/flyeagle/vectornav/raw/gps': ['/ekf_converter'],
            '/flyeagle/vectornav/raw/gps2': ['/ekf_converter'],
            '/localization/ndt_pose': ['/ekf_localizer', '/ekf_converter'],
            '/localization/twist_estimator/twist_from_ins': ['/ekf_localizer'],
            '/a2rl_localization/ahrs': ['/ekf_converter'],
        }
        generated_publishers = {
            '/localization/twist_estimator/twist_from_ins': '/ekf_converter',
            '/a2rl_localization/ahrs': '/a2rl_ahrs',
        }
        result = {}
        for topic, nodes in req.items():
            for node_name in nodes:
                endpoints = self._node_subscriptions(topic, node_name)
                if not endpoints: raise RuntimeError(f'{node_name} lacks required subscription {topic}')
                profiles = []
                for ep in endpoints:
                    p = ep.qos_profile
                    profiles.append({'node': node_name,
                        'reliability': qos_label(p.reliability, 'reliability'),
                        'durability': qos_label(p.durability, 'durability'),
                        'depth': int(p.depth)})
                    requested={'reliability':profiles[-1]['reliability'],
                               'durability':profiles[-1]['durability']}
                    if topic in generated_publishers:
                        # Independently confirmed with `ros2 node info` against
                        # the launched production converter. Its create_publisher
                        # QoS depth=1 uses rclcpp's reliable/volatile defaults.
                        offered={'reliability':'RELIABLE','durability':'VOLATILE'}
                    else:
                        offered=overrides.get(topic)
                        if not offered: raise RuntimeError(f'no bag QoS override for {topic}')
                        offered={k:str(offered[k]).upper() for k in ('reliability','durability')}
                    _check_qos_compatible(offered,requested,topic)
                result.setdefault(topic, []).extend(profiles)
        init_profiles = result['/initialpose3d']
        if any(x['reliability'] != 'RELIABLE' for x in init_profiles):
            raise RuntimeError('production EKF initialization subscription is not reliable')
        if any(x['durability'] != 'VOLATILE' for x in init_profiles):
            raise RuntimeError('unexpected initialization subscriber durability')
        return result

    def _check_sim_time(self):
        for name, client in self.parameters.items():
            future = client.get_parameters(['use_sim_time'])
            self.spin_until(future.done, 5.0, f'{name} use_sim_time parameter')
            values = future.result().values
            if len(values) != 1 or not values[0].bool_value:
                raise RuntimeError(f'{name} does not have use_sim_time=true')
            if not self._node_subscriptions('/clock',name):
                raise RuntimeError(f'{name} lacks its simulated-clock subscription')

    def _init_pose_from_input(self):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=self.config['bag_path'], storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        types = {m.name: m.type for m in reader.get_all_topics_and_types()}
        cls = get_message(types['/initialpose3d'])
        reader.set_filter(rosbag2_py.StorageFilter(topics=['/initialpose3d']))
        if not reader.has_next(): raise RuntimeError('native initialization event missing')
        _, payload, _ = reader.read_next()
        return deserialize_message(payload, cls)

    def _diagnostic_gate(self):
        status = self.diag.get('localization: ekf_localizer', {})
        vals = status.get('values', {})
        return str(vals.get('is_activated', '')).lower() == 'true'

    @staticmethod
    def _yaw(q):
        return math.atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z))

    def _write_trace(self):
        path = self.run_dir / 'native_ekf_odometry.csv'
        cols = ['stamp_ns','ros_clock_ns_at_receive','header_minus_clock_ns',
                'px','py','pz','qx','qy','qz','qw',
                'vx','vy','vz','wx','wy','wz',*[f'pcov_{i}' for i in range(36)],
                *[f'tcov_{i}' for i in range(36)]]
        # Keep the runner's numeric trajectory file parseable; frame strings
        # and the exact original Odometry CDR are retained in the MCAP.
        rows_by_stamp={r['stamp_ns']:r for r in self.odom_rows}
        unique_rows=[rows_by_stamp[t] for t in sorted(rows_by_stamp)]
        with path.open('w', newline='') as f:
            w=csv.DictWriter(f, fieldnames=cols); w.writeheader()
            w.writerows({k:r[k] for k in cols} for r in unique_rows)
        core = ['stamp_ns','px','py','pz','qx','qy','qz','qw','vx','vy','vz','wx','wy','wz']
        with (self.run_dir/'native_ekf_odometry_core.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=core); w.writeheader()
            w.writerows({k:r[k] for k in core} for r in unique_rows)
        with (self.run_dir/'native_ekf_odometry_frames.csv').open('w',newline='') as f:
            frame_cols=['stamp_ns','frame_id','child_frame_id']
            w=csv.DictWriter(f,fieldnames=frame_cols);w.writeheader()
            w.writerows({k:r[k] for k in frame_cols} for r in unique_rows)
        (self.run_dir/'native_ekf_frame_contract.json').write_text(json.dumps({
            'unique_header_frame_id':sorted({r['frame_id'] for r in self.odom_rows}),
            'unique_child_frame_id':sorted({r['child_frame_id'] for r in self.odom_rows}),
            'source':'native /localization/pose_twist_fusion_filter/kinematic_state Odometry',
        },indent=2)+'\n')
        dpath = self.run_dir / 'production_ekf_diagnostics.csv'
        with dpath.open('w', newline='') as f:
            cols_d=['stamp_ns','name','level','message','values_json']
            w=csv.DictWriter(f, fieldnames=cols_d); w.writeheader(); w.writerows(self.diag_rows)

    def _start_native_recorder(self, qos_report, timeout):
        output = self.run_dir / 'native_ekf_recording'
        topics = ['/clock','/initialpose3d','/localization/lidar_match','/localization/ndt_pose',
            '/localization/twist_estimator/twist_from_ins',
            '/localization/pose_twist_fusion_filter/kinematic_state','/diagnostics',
            '/flyeagle/state_report/ekf_state']
        log = (self.run_dir / 'native_recorder.log').open('w')
        cmd=['ros2','bag','record','--storage','mcap','-o',str(output),'--topics',*topics]
        proc=subprocess.Popen(cmd, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT,
                              start_new_session=True, text=True)
        try:
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                if proc.poll() is not None: raise RuntimeError('native Odometry rosbag recorder exited early')
                ready=True
                for topic in topics:
                    subs=[e for e in self._endpoints(topic)
                          if e.node_name.startswith('rosbag2_recorder')]
                    if not subs: ready=False; break
                if ready: return proc, log, cmd
                self.rclpy.spin_once(self.node, timeout_sec=0.1)
            raise RuntimeError('native Odometry recorder subscriptions did not become ready')
        except Exception:
            self._stop_recorder(proc,log)
            raise

    @staticmethod
    def _stop_recorder(proc, log):
        if proc and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try: proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        if log: log.close()

    def run(self, player, stack, qos_report):
        from replay_test_runner import _check_qos_compatible, qos_label
        timeout=float(self.config.get('discovery_timeout_s',60))
        self.spin_until(lambda:'/rosbag2_player' in self._names(),timeout,'rosbag2 player node')
        self.spin_until(lambda:len(self._endpoints('/clock',True))==1,timeout,'unique /clock publisher')
        if self._endpoints('/clock',True)[0].node_name!='rosbag2_player':
            raise RuntimeError('recorded SIM-0 bag must be the only /clock publisher')
        init_topic=self.config['initialization']['topic']
        self.spin_until(lambda:any(e.node_name=='rosbag2_player' for e in self._endpoints(init_topic,True)),
                        timeout,'recorded initialization publisher')
        init_pub=[e for e in self._endpoints(init_topic,True) if e.node_name=='rosbag2_player']
        if len(init_pub)!=1: raise RuntimeError('expected one initialization publisher')
        if qos_label(init_pub[0].qos_profile.reliability,'reliability')!='RELIABLE' or \
           qos_label(init_pub[0].qos_profile.durability,'durability')!='TRANSIENT_LOCAL':
            raise RuntimeError('recorded original initialization event has incompatible QoS')
        qos_overrides=__import__('yaml').safe_load(Path(self.config['qos_override_file']).read_text())
        publisher_qos={}
        for topic in self.config['topics']:
            if topic in (init_topic,'/clock'): continue
            self.spin_until(lambda t=topic:any(e.node_name=='rosbag2_player' for e in self._endpoints(t,True)),
                            timeout,f'bag publisher {topic}')
            eps=[e for e in self._endpoints(topic,True) if e.node_name=='rosbag2_player']
            if len(eps)!=1: raise RuntimeError(f'expected single bag publisher for {topic}')
            offered={'reliability':qos_label(eps[0].qos_profile.reliability,'reliability'),
                     'durability':qos_label(eps[0].qos_profile.durability,'durability')}
            publisher_qos[topic]=offered
            for ep in self.node.get_subscriptions_info_by_topic(topic):
                requested={'reliability':qos_label(ep.qos_profile.reliability,'reliability'),
                           'durability':qos_label(ep.qos_profile.durability,'durability')}
                _check_qos_compatible(offered,requested,topic)
        paused=self._call(self.is_paused,self._IsPaused.Request(),5.0,'player is_paused')
        if not paused.paused: raise RuntimeError('player did not start paused')

        rows=self.audit['rows']; init_index=int(self.audit['init_index'])
        batch=int(self.config.get('pre_roll_batch_size',64)); since=0
        for i,(_,topic,_) in enumerate(rows[:init_index]):
            reply=self._call(self.play_next,self._PlayNext.Request(),10.0,'pre-init play_next')
            if not reply.success: raise RuntimeError(f'player refused pre-init record {i}')
            since+=1
            if since>=batch:
                self.rclpy.spin_once(self.node,timeout_sec=0.02); since=0
            if stack.poll() is not None: raise RuntimeError('production stack exited during pre-roll')
        self.spin_until(lambda:self.clock_ns is not None and self.clock_ns>=self.init_header,
                        float(self.config.get('initialization_timeout_s',20)),
                        'SIM-0 /clock reaches original init Header')
        age=self.clock_ns-self.init_header
        limit=int(self.config['initialization'].get('max_clock_header_age_ns',500_000_000))
        if not 0<=age<=limit: raise RuntimeError(f'init clock/Header age {age} ns exceeds {limit} ns')

        def ahrs_inputs_received():
            log=self.event_log.read_text(errors='replace') if self.event_log.exists() else ''
            return (self.vectornav_imu_count > 0 and self.vectornav_attitude_count > 0 and
                    'FA8_TEST_VECTORNAV_IMU_COUNT=1' in log and
                    'FA8_TEST_VECTORNAV_ATTITUDE_COUNT=1' in log)
        self.spin_until(ahrs_inputs_received,
                        float(self.config.get('sensor_barrier_timeout_s',10)),
                        'actual AHRS VectorNav IMU/Attitude callbacks')

        init_msg=self._init_pose_from_input()
        init_step=self._call(self.play_next,self._PlayNext.Request(),10.0,'original init event step')
        if not init_step.success: raise RuntimeError('player refused original init event')
        activate=self._call(self.activate,SetBool.Request(data=True),
                            float(self.config.get('initialization_timeout_s',20)),
                            'production EKF trigger_node')
        if not activate.success: raise RuntimeError(f'production activation refused: {activate.message}')
        self.spin_until(self._diagnostic_gate,float(self.config.get('initialization_timeout_s',20)),
                        'production EKF native is_activated diagnostic')
        def odom_proves_init():
            for m in self.odom_messages:
                if ns(m.header.stamp)<self.init_header: continue
                if m.header.frame_id!='map' or m.child_frame_id!='base_link': continue
                p=init_msg.pose.pose.position; q=init_msg.pose.pose.orientation
                op=m.pose.pose.position; oq=m.pose.pose.orientation
                pos_err=math.hypot(op.x-p.x,op.y-p.y)
                yaw_err=abs((self._yaw(oq)-self._yaw(q)+math.pi)%(2*math.pi)-math.pi)
                if pos_err<=0.005 and yaw_err<=math.radians(0.1): return True
            return False
        self.spin_until(odom_proves_init,float(self.config.get('initialization_timeout_s',20)),
                        'native map/base_link Odometry consistent with unchanged init payload')
        init_odoms=[m for m in self.odom_messages if ns(m.header.stamp)>=self.init_header
                    and m.header.frame_id=='map' and m.child_frame_id=='base_link']
        init_state=init_odoms[-1]
        ip=init_msg.pose.pose.position; op=init_state.pose.pose.position
        iq=init_msg.pose.pose.orientation; oq=init_state.pose.pose.orientation
        init_qualification={'status':'PASS','init_header_ns':self.init_header,
            'init_payload_sha256':self.audit['init']['payload_sha256'],
            'activation_service':self.config.get('production_ekf_service','/trigger_node'),
            'diagnostic_name':'localization: ekf_localizer','is_activated':True,
            'odometry_topic':self.config['state_topic'],'odometry_header_ns':ns(init_state.header.stamp),
            'header_frame_id':init_state.header.frame_id,'child_frame_id':init_state.child_frame_id,
            'initial_xy_delta_m':math.hypot(op.x-ip.x,op.y-ip.y),
            'initial_yaw_delta_rad':abs((self._yaw(oq)-self._yaw(iq)+math.pi)%(2*math.pi)-math.pi),
            'first_ndt_header_ns':self.first_ndt_header_ns,
            'first_ndt_observation_id':self.first_ndt_observation_id,
            'vectornav_imu_count_at_init':self.vectornav_imu_count,
            'vectornav_attitude_count_at_init':self.vectornav_attitude_count,
            'ahrs_vectornav_imu_callback_count_at_init':max(map(int,re.findall(r'FA8_TEST_VECTORNAV_IMU_COUNT=(\d+)', self.event_log.read_text(errors='replace'))),default=0),
            'ahrs_vectornav_attitude_callback_count_at_init':max(map(int,re.findall(r'FA8_TEST_VECTORNAV_ATTITUDE_COUNT=(\d+)', self.event_log.read_text(errors='replace'))),default=0),
            'ahrs_output_count_at_init':self.ahrs_output_count,
            'clock_header_age_at_init_ns':age,'source_clock_ns':self.clock_ns}
        (self.run_dir/'production_ekf_initialization_qualification.json').write_text(
            json.dumps(init_qualification,indent=2)+'\n')

        recorder=recorder_log=None; recorder_cmd=None
        try:
            recorder,recorder_log,recorder_cmd=self._start_native_recorder(qos_report,timeout)
            paused=self._call(self.is_paused,self._IsPaused.Request(),5.0,'paused after init')
            if not paused.paused: raise RuntimeError('player advanced past init barrier unexpectedly')
            self._call(self.toggle,self._TogglePaused.Request(),5.0,'resume 10-second post-init window')
            deadline=time.monotonic()+float(self.config.get('playback_timeout_s',120))
            while player.poll() is None and time.monotonic()<deadline:
                self.rclpy.spin_once(self.node,timeout_sec=0.05)
                if stack.poll() is not None: raise RuntimeError('production stack exited in short window')
            if player.poll() is None: raise RuntimeError('short-window player failed to reach EOF')
            if player.returncode!=0: raise RuntimeError(f'player exited with {player.returncode}')
            self.spin_until(lambda:self.clock_ns is not None and
                self.clock_ns>=self.audit['last_record_ns']-int(self.config.get('clock_eof_tolerance_ns',100_000_000)),
                float(self.config.get('completion_barrier_timeout_s',30)),'final recorded SIM-0 clock')
        finally:
            self._stop_recorder(recorder,recorder_log)
        if self.clock_backwards: raise RuntimeError(f'/clock moved backwards {self.clock_backwards} times')
        self._write_trace()
        if len(self.odom_rows)<10: raise RuntimeError(f'too few native EKF Odometry messages: {len(self.odom_rows)}')
        init_index=int(self.audit['init_index'])
        barrier_clock_index=max(i for i,row in enumerate(self.audit['rows'][:init_index])
                                if row[1]==self.config.get('clock_topic','/clock'))
        return {'status':'PASS','domain_id':self.domain_id,'init':self.audit['init'],
            'init_index':init_index,'native_init_log':'production diagnostic is_activated=True; Odometry matches original init',
            'event_order':{'init_index':init_index,'barrier_clock_index':barrier_clock_index},
            'native_initialized':'true','final_receive_counts':{},
            'native_initialization_qualification':init_qualification,
            'short_window':{k:self.audit[k] for k in ('record_window_start_ns','record_window_end_ns',
                'first_record_ns','last_record_ns','selected_duration_ns','selected_event_count')},
            'native_odometry_rows':len(self.odom_rows),'native_diagnostics_rows':len(self.diag_rows),
            'ahrs_output_count':self.ahrs_output_count,
            'vectornav_imu_count':self.vectornav_imu_count,
            'vectornav_attitude_count':self.vectornav_attitude_count,
            'first_ndt_header_ns':self.first_ndt_header_ns,
            'first_ndt_observation_id':self.first_ndt_observation_id,
            'clock_first_ns':self.clock_first_ns,'clock_final_ns':self.clock_ns,
            'clock_observed_count':self.clock_count,'clock_backwards':self.clock_backwards,
            'qos_subscriptions':qos_report,'bag_publishers_qos':publisher_qos,
            'native_recorder_command':recorder_cmd,'native_recording_dir':str(self.run_dir/'native_ekf_recording'),
            'continuous_playback_complete':True,'player_returncode':player.returncode}

    def _counts(self):
        return {}


def run_existing_runner(config, output, runs=1):
    import importlib.util
    import sys
    runner_path=Path(__file__).resolve().parents[1] / 'replay_test_runner' / 'replay_test_runner.py'
    sys.path.insert(0,str(runner_path.parent))
    spec=importlib.util.spec_from_file_location('replay_test_runner',runner_path)
    runner=importlib.util.module_from_spec(spec); sys.modules['replay_test_runner']=runner
    spec.loader.exec_module(runner)
    runner.ReplayCoordinator=ProductionEKFReplayCoordinator
    return runner.qualify(Path(config).resolve(),Path(output).resolve(),runs)


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args()
    print(json.dumps(run_existing_runner(a.config,a.output,1),indent=2))
