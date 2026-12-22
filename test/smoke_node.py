"""Manual isolated ROS smoke: prediction visibility and gated formal output."""
import os
import subprocess
import time
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String
from vectornav_msgs.msg import GpsGroup
from vectornav_msgs.msg import ImuGroup
from eav25_bsu_msgs.msg import Kistler, KistlerStatus
from eav26_bsu_msgs.msg import WheelSpeed
from rclpy.node import Node
from std_srvs.srv import SetBool
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from eskf_localizer.srv import SetSensorModes
from eskf_localizer.srv import GetHistoricalPose


def main():
    binary = os.environ['ESKF_NODE_BINARY']
    config = os.environ['ESKF_CONFIG']
    proc = subprocess.Popen([binary, '--ros-args', '-r', '__ns:=/eskf_test',
                             '--params-file', config], stdout=subprocess.DEVNULL)
    rclpy.init()
    node = Node('eskf_smoke')
    poses = []
    prediction_poses = []
    diagnostics = []
    state_messages = []
    node.create_subscription(Odometry, '/localization/pose_twist_fusion_filter/kinematic_state',
                             poses.append, 10)
    node.create_subscription(PoseStamped, '/localization/eskf/prediction',
                             prediction_poses.append, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/eskf_test/diagnostics', diagnostics.append, 10)
    node.create_subscription(String, '/eskf_state', state_messages.append, 10)
    init_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose3d', init_qos)
    imu_pub = node.create_publisher(Imu, '/sensor/bosch/imu', qos_profile_sensor_data)
    vectornav_pub = node.create_publisher(ImuGroup, '/vectornav/raw/imu', qos_profile_sensor_data)
    lidar_pub = node.create_publisher(PoseWithCovarianceStamped, '/localization/ndt_pose', 10)
    gnss_pub = node.create_publisher(GpsGroup, '/vectornav/raw/gps', 10)
    optical_pub = node.create_publisher(Kistler, '/sensor/kistler/measurement', qos_profile_sensor_data)
    optical_status_pub = node.create_publisher(KistlerStatus, '/sensor/kistler/status', qos_profile_sensor_data)
    wheel_pub = node.create_publisher(WheelSpeed, '/vehicle/eav26_bsu/wheels_speed', 10)
    client = node.create_client(SetSensorModes, '/eskf_test/set_sensor_modes')
    history_client = node.create_client(GetHistoricalPose, '/eskf_test/get_historical_pose')
    trigger_client = node.create_client(SetBool, '/eskf_test/trigger_node')
    def stamp(message, ns):
        message.header.stamp.sec = ns // 1_000_000_000
        message.header.stamp.nanosec = ns % 1_000_000_000
    velocity_origin = None
    imu_headers = []
    def maintain_live_inputs(duration_s, imu_enabled=True, vectornav_enabled=True,
                             velocity_enabled=True, lidar_enabled=True):
        nonlocal velocity_origin
        end = time.monotonic() + duration_s
        next_lidar = 0.0
        while time.monotonic() < end:
            ns = time.time_ns()
            if velocity_enabled and velocity_origin is None:
                velocity_origin = time.monotonic()
            if imu_enabled:
                imu = Imu()
                imu.header.frame_id = 'imu_bosch'
                stamp(imu, ns)
                imu.linear_acceleration.z = 9.80665
                imu_pub.publish(imu)
                imu_headers.append(ns)
            if vectornav_enabled:
                vn = ImuGroup()
                vn.header.frame_id = 'vectornav'
                stamp(vn, ns)
                vn.group_fields = ImuGroup.IMUGROUP_UNCOMPACCEL | ImuGroup.IMUGROUP_UNCOMPGYRO
                vn.uncompaccel.z = 9.80665
                vectornav_pub.publish(vn)
            if velocity_enabled:
                stamp(kistler_status, ns)
                optical_status_pub.publish(kistler_status)
                stamp(optical, ns)
                optical_pub.publish(optical)
                stamp(wheel, ns)
                wheel_pub.publish(wheel)
            if lidar_enabled and time.monotonic() >= next_lidar:
                pose = PoseWithCovarianceStamped()
                stamp(pose, ns - 30_000_000)
                pose.header.frame_id = 'map'
                pose.pose.pose.position.x = 10.0 + 2.0 * max(
                    0.0, time.monotonic() - (velocity_origin or time.monotonic()) - 0.03)
                pose.pose.pose.orientation.w = 1.0
                for index, value in [(0, 0.25), (7, 0.25), (14, 0.25),
                                     (21, 0.01), (28, 0.01), (35, 0.01)]:
                    pose.pose.covariance[index] = value
                lidar_pub.publish(pose)
                next_lidar = time.monotonic() + 0.1
            rclpy.spin_once(node, timeout_sec=0.001)
            time.sleep(0.004)
    try:
        deadline = time.monotonic() + 8
        while not client.wait_for_service(timeout_sec=0.1):
            if time.monotonic() > deadline:
                raise RuntimeError('node service unavailable')
        assert trigger_client.wait_for_service(timeout_sec=2.0)
        rejected = SetBool.Request()
        rejected.data = True
        future = trigger_client.call_async(rejected)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        assert future.done() and not future.result().success, 'activation before initialization must fail'
        # A not-yet-healthy activation request persists. Cancel it explicitly
        # before checking that the initialized node remains publication-gated.
        cancelled = SetBool.Request()
        cancelled.data = False
        future = trigger_client.call_async(cancelled)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        assert future.done() and future.result().success
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = node.get_clock().now().to_msg()
        initial.pose.pose.position.x = 10.0
        initial.pose.pose.orientation.w = 1.0
        for _ in range(4):
            pose_pub.publish(initial)
            rclpy.spin_once(node, timeout_sec=0.1)
        t = node.get_clock().now().nanoseconds
        last_imu_ns = t
        for i in range(30):
            m = Imu()
            m.header.frame_id = 'imu_bosch'
            ns = time.time_ns()
            last_imu_ns = ns
            m.header.stamp.sec = ns // 1_000_000_000
            m.header.stamp.nanosec = ns % 1_000_000_000
            # Bosch x/y axes are reversed relative to base_link; z is unchanged.
            m.linear_acceleration.z = 9.80665
            imu_pub.publish(m)
            rclpy.spin_once(node, timeout_sec=0.02)
        assert not poses, 'formal Odometry must remain gated before trigger activation'
        kistler_status = KistlerStatus()
        kistler_status.stst = 0
        optical = Kistler()
        optical.header.frame_id = 'kistler'
        # The injected pose follows the same 2 m/s longitudinal motion during
        # the no-position interval and subsequent recovery.
        optical.velocity_raw.x = 2.0
        optical.velocity_raw.y = 0.0
        req = SetSensorModes.Request()
        req.use_lidar_pose = True
        req.use_gnss = 0
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success
        gps = GpsGroup()
        gps.group_fields = GpsGroup.GPSGROUP_POSLLA | GpsGroup.GPSGROUP_POSU
        gps.fix = 8
        gps.poslla.x = 24.4710399
        gps.poslla.z = 0.0
        gps.posu.x = gps.posu.y = gps.posu.z = 1.0
        wheel = WheelSpeed()
        wheel.rl_rad_s = wheel.rr_rad_s = 4.0
        # Exercise the bootstrap activation path before any NDT update exists.
        maintain_live_inputs(0.2, lidar_enabled=False)
        invalid_imu = Imu()
        invalid_imu.header.frame_id = 'wrong_imu_frame'
        stamp(invalid_imu, time.time_ns())
        imu_pub.publish(invalid_imu)
        # A 50 ms blocking spin here can starve both IMU publishers for a full gap.
        rclpy.spin_once(node, timeout_sec=0.001)
        assert not poses, 'Odometry appeared before publication activation'
        assert prediction_poses, 'initialized ESKF prediction should be visible before activation'
        assert state_messages[-1].data == 'INITIALIZED', state_messages[-1].data
        request = GetHistoricalPose.Request()
        assert len(imu_headers) >= 12
        query_ns = imu_headers[-12]
        request.stamp.sec = query_ns // 1_000_000_000
        request.stamp.nanosec = query_ns % 1_000_000_000
        future = history_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success, (
            future.result().reason if future.done() else 'history query timeout')
        assert math.isfinite(future.result().pose.pose.pose.position.x)
        enabled = SetBool.Request()
        enabled.data = True
        future = trigger_client.call_async(enabled)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success, future.result().message if future.done() else 'activation timeout'
        maintain_live_inputs(3.2, lidar_enabled=False)
        assert state_messages[-1].data == 'LOST', 'active filter without first position fix must time out'
        assert any(s.data == 'DEGRADED' for s in state_messages)
        previous = poses[-1].header.stamp
        maintain_live_inputs(0.25, lidar_enabled=False)
        assert state_messages[-1].data == 'LOST'
        assert poses[-1].header.stamp != previous, 'LOST must not close an active publication gate'
        overall = next(s for s in diagnostics[-1].status if s.name == 'eskf_localizer/state')
        fields = {v.key: v.value for v in overall.values}
        assert overall.message == 'LOST' and fields['publication_active'] == 'true'
        # Recover from NDT alone before GNSS can mask a broken LiDAR path.
        maintain_live_inputs(0.45)
        assert state_messages[-1].data == 'TRACKING', 'NDT-only recovery failed'
        req.use_gnss = 1
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success
        # This synthetic fix is at the antenna, 3.247 m ahead of the moving rear axle.
        east_m = 10.0 + 2.0 * (time.monotonic() - velocity_origin) + 3.247
        gps.poslla.y = 54.605548 + east_m / (111320.0 * math.cos(math.radians(gps.poslla.x)))
        stamp(gps, time.time_ns())
        gnss_pub.publish(gps)
        maintain_live_inputs(1.2)
        assert state_messages[-1].data == 'TRACKING', 'NDT updates did not close the activation loop'
        names = {s.name for array in diagnostics for s in array.status}
        assert 'eskf_localizer/LIDAR' in names, names
        assert 'eskf_localizer/GNSS' in names, names
        assert 'eskf_localizer/KISTLER' in names, names
        assert 'eskf_localizer/KISTLER_VX' in names, names
        assert 'eskf_localizer/receive/LIDAR' in names, names
        latest = {s.name: s for array in diagnostics for s in array.status}
        counts = {}
        for source in ('LIDAR', 'GNSS', 'KISTLER', 'KISTLER_VX'):
            status = latest['eskf_localizer/' + source]
            counts[source] = int(next(v.value for v in status.values if v.key == 'accepted'))
            assert counts[source] > 0, (source, status.message,
                                        {key: (value.message, next((x.value for x in value.values if x.key == 'accepted'), ''))
                                         for key, value in latest.items()})
        assert int(next(v.value for v in latest['eskf_localizer/IMU_BOSCH'].values
                        if v.key == 'rejected')) > 0, 'invalid IMU frame was not reported'
        maintain_live_inputs(0.65, lidar_enabled=False)
        latest = {s.name: s for array in diagnostics for s in array.status}
        receive_lidar = latest['eskf_localizer/receive/LIDAR']
        assert receive_lidar.message == 'RECEIVE_TIMEOUT', receive_lidar.message
        maintain_live_inputs(0.8)
        latest = {s.name: s for array in diagnostics for s in array.status}
        receive_lidar = latest['eskf_localizer/receive/LIDAR']
        assert receive_lidar.message == 'RECEIVING', receive_lidar.message
        maintain_live_inputs(0.45, velocity_enabled=False)
        latest = {s.name: s for array in diagnostics for s in array.status}
        assert latest['eskf_localizer/receive/KISTLER'].message == 'RECEIVE_TIMEOUT'
        assert latest['eskf_localizer/receive/WHEEL'].message == 'RECEIVE_TIMEOUT'
        maintain_live_inputs(0.8)
        latest = {s.name: s for array in diagnostics for s in array.status}
        assert latest['eskf_localizer/receive/KISTLER'].message == 'RECEIVING'
        assert state_messages[-1].data == 'TRACKING', 'position tracking did not survive velocity dropout'
        fields = {v.key: v.value for v in latest['eskf_localizer/state'].values}
        assert fields['clock'] == 'RUNNING' and fields['use_gnss'] == '1', fields
        assert fields['input_dropped_total'] == '0' and math.isfinite(float(fields['odometry_age_s']))
        for command in (cancelled, cancelled, enabled, enabled):
            future = trigger_client.call_async(command)
            rclpy.spin_until_future_complete(node, future, timeout_sec=3)
            assert future.done() and future.result().success
            maintain_live_inputs(0.1)
            count = len(poses)
            maintain_live_inputs(0.12)
            assert (len(poses) > count) == command.data
        assert state_messages[-1].data == 'TRACKING'
        print(f'SMOKE_OK odometry_count={len(poses)} prediction_count={len(prediction_poses)} '
              f'history=true mode_switch=true first_position_timeout_recovery=true '
              f'invalid_frame=true receive_timeout_recovery=true '
              f'velocity_dropout_recovery=true accepted={counts}')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()


if __name__ == '__main__':
    main()
