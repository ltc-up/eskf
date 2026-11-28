"""Manual isolated ROS smoke: initial pose + Bosch IMU without GNSS."""
import os
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from vectornav_msgs.msg import GpsGroup
from eav25_bsu_msgs.msg import Kistler, KistlerStatus
from eav26_bsu_msgs.msg import WheelSpeed
from rclpy.node import Node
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
    deskew_poses = []
    diagnostics = []
    node.create_subscription(Odometry, '/eskf_test/localization/pose_twist_fusion_filter/kinematic_state',
                             poses.append, 10)
    node.create_subscription(PoseStamped, '/eskf_test/localization/deskew/pose',
                             deskew_poses.append, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/eskf_test/diagnostics', diagnostics.append, 10)
    init_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose3d', init_qos)
    imu_pub = node.create_publisher(Imu, '/sensor/bosch/imu', qos_profile_sensor_data)
    lidar_pub = node.create_publisher(PoseWithCovarianceStamped, '/localization/ndt_pose', 10)
    gnss_pub = node.create_publisher(GpsGroup, '/vectornav/raw/gps', 10)
    optical_pub = node.create_publisher(Kistler, '/sensor/kistler/measurement', qos_profile_sensor_data)
    optical_status_pub = node.create_publisher(KistlerStatus, '/sensor/kistler/status', qos_profile_sensor_data)
    wheel_pub = node.create_publisher(WheelSpeed, '/vehicle/eav26_bsu/wheels_speed', 10)
    client = node.create_client(SetSensorModes, '/eskf_test/set_sensor_modes')
    history_client = node.create_client(GetHistoricalPose, '/eskf_test/get_historical_pose')
    def stamp(message, ns):
        message.header.stamp.sec = ns // 1_000_000_000
        message.header.stamp.nanosec = ns % 1_000_000_000
    try:
        deadline = time.monotonic() + 8
        while not client.wait_for_service(timeout_sec=0.1):
            if time.monotonic() > deadline:
                raise RuntimeError('node service unavailable')
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        initial.header.stamp = node.get_clock().now().to_msg()
        initial.pose.pose.position.x = 10.0
        initial.pose.pose.orientation.w = 1.0
        for _ in range(4):
            pose_pub.publish(initial)
            rclpy.spin_once(node, timeout_sec=0.1)
        t = node.get_clock().now().nanoseconds
        for i in range(30):
            m = Imu()
            m.header.frame_id = 'imu_bosch'
            ns = t + i * 10_000_000
            m.header.stamp.sec = ns // 1_000_000_000
            m.header.stamp.nanosec = ns % 1_000_000_000
            # Bosch x/y axes are reversed relative to base_link; z is unchanged.
            m.linear_acceleration.z = 9.80665
            imu_pub.publish(m)
            rclpy.spin_once(node, timeout_sec=0.02)
        assert poses, 'no Odometry after LiDAR-only init and Bosch propagation'
        assert poses[-1].header.frame_id == 'map'
        assert poses[-1].child_frame_id == 'base_link'
        assert deskew_poses, 'no ESKF prediction PoseStamped for LiDAR deskew'
        request = GetHistoricalPose.Request()
        request.stamp.sec = (t + 150_000_000) // 1_000_000_000
        request.stamp.nanosec = (t + 150_000_000) % 1_000_000_000
        future = history_client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success
        assert abs(future.result().pose.pose.pose.position.x - 10.0) < 0.1
        status = KistlerStatus()
        stamp(status, t + 200_000_000)
        status.stst = 0
        optical_status_pub.publish(status)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.02)
        optical = Kistler()
        stamp(optical, t + 210_000_000)
        optical.header.frame_id = 'kistler'
        optical.velocity_raw.x = 2.0
        optical.velocity_raw.y = 0.2
        optical_pub.publish(optical)
        lidar = PoseWithCovarianceStamped()
        stamp(lidar, t + 280_000_000)
        lidar.header.frame_id = 'map'
        lidar.pose.pose.position.x = 10.0
        lidar.pose.pose.orientation.w = 1.0
        for index, value in [(0, 0.25), (7, 0.25), (14, 0.25),
                             (21, 0.01), (28, 0.01), (35, 0.01)]:
            lidar.pose.covariance[index] = value
        lidar_pub.publish(lidar)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.02)
        req = SetSensorModes.Request()
        req.use_lidar_pose = True
        req.use_gnss = 1
        req.use_kistler = True
        req.use_wheel_fallback = True
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        assert future.done() and future.result().success
        gps = GpsGroup()
        stamp(gps, t + 270_000_000)
        gps.group_fields = GpsGroup.GPSGROUP_POSLLA | GpsGroup.GPSGROUP_POSU
        gps.fix = 8
        gps.poslla.x = 24.4710399
        gps.poslla.y = 54.6056467
        gps.poslla.z = 0.0
        gps.posu.x = gps.posu.y = gps.posu.z = 1.0
        gnss_pub.publish(gps)
        status.stst = 1
        stamp(status, t + 300_000_000)
        optical_status_pub.publish(status)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.02)
        wheel = WheelSpeed()
        stamp(wheel, t + 310_000_000)
        wheel.rl_rad_s = wheel.rr_rad_s = 4.0
        wheel_pub.publish(wheel)
        for i in range(30, 50):
            m = Imu()
            m.header.frame_id = 'imu_bosch'
            stamp(m, t + i * 10_000_000)
            m.linear_acceleration.z = 9.80665
            imu_pub.publish(m)
            rclpy.spin_once(node, timeout_sec=0.02)
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.05)
        names = {s.name for array in diagnostics for s in array.status}
        assert 'eskf_localizer/LIDAR' in names, names
        assert 'eskf_localizer/GNSS' in names, names
        assert 'eskf_localizer/KISTLER' in names, names
        assert 'eskf_localizer/WHEEL' in names, names
        latest = {s.name: s for array in diagnostics for s in array.status}
        counts = {}
        for source in ('LIDAR', 'GNSS', 'KISTLER', 'WHEEL'):
            status = latest['eskf_localizer/' + source]
            counts[source] = int(next(v.value for v in status.values if v.key == 'accepted'))
            assert counts[source] > 0, (source, status.message,
                                        {key: (value.message, next((x.value for x in value.values if x.key == 'accepted'), ''))
                                         for key, value in latest.items()})
        print(f'SMOKE_OK odometry_count={len(poses)} history=true mode_switch=true accepted={counts}')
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
