import os
import tempfile
import subprocess
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from eav25_bsu_msgs.msg import Kistler, KistlerStatus, Wheels_Speed_01
from eskf_localizer.srv import Relocalize
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import SetBool


DOMAIN = int(os.environ.get("ESKF_FAULT_TEST_DOMAIN", "77"))
BINARY = os.environ["ESKF_NODE_BINARY"]
CONFIG = os.environ["ESKF_CONFIG"]


def stamp(msg, ns):
    msg.header.stamp.sec = ns // 1_000_000_000
    msg.header.stamp.nanosec = ns % 1_000_000_000


class Probe(Node):
    def __init__(self):
        super().__init__("i5_relocalize_probe")
        self.imu_pub = self.create_publisher(Imu, "/sensor/bosch/imu", qos_profile_sensor_data)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose3d", qos)
        self.final_pose_pub = self.create_publisher(PoseStamped, "/global_init/debug/final_pose", qos)
        self.status_pub = self.create_publisher(KistlerStatus, "/sensor/kistler/status",
                                                qos_profile_sensor_data)
        self.speed_pub = self.create_publisher(Kistler, "/sensor/kistler/measurement",
                                               qos_profile_sensor_data)
        self.raw_wheel_pub = self.create_publisher(
            Wheels_Speed_01, "/flyeagle/a2rl/eav25_bsu/wheels_speed_01",
            qos_profile_sensor_data)
        self.legacy_wheel_pub = self.create_publisher(
            TwistWithCovarianceStamped, "/localization/wheel_velocity", 10)
        self.odom_sub = self.create_subscription(
            Odometry, "/localization/pose_twist_fusion_filter/kinematic_state",
            self.on_odom, 10)
        self.diag_sub = self.create_subscription(DiagnosticArray, "/eskf_test/diagnostics",
                                                 lambda _: None, 10)
        self.client = self.create_client(Relocalize, "/eskf_test/relocalize")
        self.trigger_client = self.create_client(SetBool, "/eskf_test/trigger_node")
        self.odom_seen = False
        self.last_odom_x = 0.0
        self.speed_mps = 2.0
        self.wheel_speed_mps = 0.0
        self.raw_wheel_enabled = True
        self.kistler_status = 0
        self.publish_kistler = True
        self.imu_enabled = True
        self.last_imu_ns = 0
        self.imu_count = 0
        self.allow_initial_pose = False
        self.initial_sent = False
        self.timer = self.create_timer(0.005, self.tick)

    def on_odom(self, message):
        self.odom_seen = True
        self.last_odom_x = message.pose.pose.position.x

    def tick(self):
        now_ns = self.get_clock().now().nanoseconds
        if self.imu_enabled:
            imu = Imu()
            imu.header.frame_id = "imu_bosch"
            self.last_imu_ns = now_ns
            stamp(imu, now_ns)
            imu.linear_acceleration.z = 9.80665
            self.imu_pub.publish(imu)
            self.imu_count += 1
        status = KistlerStatus()
        status.header.frame_id = "kistler"
        stamp(status, now_ns)
        status.stst = self.kistler_status
        self.status_pub.publish(status)
        speed = Kistler()
        speed.header.frame_id = "kistler"
        stamp(speed, now_ns)
        speed.velocity_raw.x = self.speed_mps
        speed.velocity_raw.y = 0.0
        speed.resultant_velocity_raw.x = self.speed_mps
        if self.publish_kistler:
            self.speed_pub.publish(speed)
        raw_wheel = Wheels_Speed_01()
        raw_wheel.timestamp.nanoseconds = now_ns
        wheel_rate = self.wheel_speed_mps / 0.30672
        raw_wheel.wss_speed_fl_rad_s = wheel_rate
        raw_wheel.wss_speed_fr_rad_s = wheel_rate
        raw_wheel.wss_speed_rl_rad_s = wheel_rate
        raw_wheel.wss_speed_rr_rad_s = wheel_rate
        if self.raw_wheel_enabled:
            self.raw_wheel_pub.publish(raw_wheel)
        legacy_wheel = TwistWithCovarianceStamped()
        stamp(legacy_wheel, now_ns)
        legacy_wheel.header.frame_id = "base_link"
        legacy_wheel.twist.twist.linear.x = self.wheel_speed_mps
        legacy_wheel.twist.covariance[0] = 0.01
        self.legacy_wheel_pub.publish(legacy_wheel)
        if self.allow_initial_pose and not self.initial_sent and self.imu_count >= 2:
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = "map"
            stamp(pose, now_ns)
            pose.pose.pose.position.x = 10.0
            pose.pose.pose.orientation.w = 1.0
            self.pose_pub.publish(pose)
            self.initial_sent = True


def spin_until(executor, predicate, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)
        if predicate():
            return True
    return False


def run_for(executor, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)


def call(executor, node, pose_stamp_ns, confirmed):
    request = Relocalize.Request()
    request.stationary_confirmed = confirmed
    request.pose.header.frame_id = "map"
    stamp(request.pose, pose_stamp_ns)
    request.pose.pose.pose.position.x = 12.0
    request.pose.pose.pose.orientation.w = 1.0
    future = node.client.call_async(request)
    if not spin_until(executor, future.done, 3.0):
        raise RuntimeError("relocalize service timed out")
    return future.result()


def publish_scan_result(node, stamp_ns):
    final = PoseStamped()
    final.header.frame_id = "map"
    stamp(final, stamp_ns)
    final.pose.orientation.w = 1.0
    node.final_pose_pub.publish(final)


def publish_init_pose(node, stamp_ns, x):
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = "map"
    stamp(pose, stamp_ns)
    pose.pose.pose.position.x = x
    pose.pose.pose.orientation.w = 1.0
    node.pose_pub.publish(pose)


def main():
    os.environ["ROS_DOMAIN_ID"] = str(DOMAIN)
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    log = tempfile.NamedTemporaryFile(mode="w", dir=os.environ.get("ROS_LOG_DIR"),
                                      prefix="relocalize-", suffix=".log", delete=False)
    proc = subprocess.Popen([BINARY, "--ros-args", "-r", "__ns:=/eskf_test",
                            "--params-file", CONFIG, "-p", "use_sim_time:=false",
                            "-p", "use_legacy_wheel_twist:=true"],
                           stdout=log, stderr=subprocess.STDOUT,
                           env=os.environ.copy())
    rclpy.init()
    node = Probe()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        # EskfNode resolves seven optional TF extrinsics synchronously during construction.
        # Let that bounded startup finish before interpreting service/odometry readiness.
        run_for(executor, 2.0)
        if not spin_until(executor, node.client.service_is_ready, 10.0):
            raise RuntimeError("service unavailable")
        if not spin_until(executor, node.trigger_client.service_is_ready, 10.0):
            raise RuntimeError("activation service unavailable")
        if not spin_until(executor, lambda: node.imu_pub.get_subscription_count() > 0, 3.0):
            raise RuntimeError("IMU subscription unavailable")
        run_for(executor, 0.2)
        node.allow_initial_pose = True
        if not spin_until(executor, lambda: node.initial_sent, 1.0):
            raise RuntimeError("synthetic initial pose was not sent")
        run_for(executor, 0.05)
        activate = SetBool.Request()
        activate.data = True
        future = node.trigger_client.call_async(activate)
        if not spin_until(executor, future.done, 3.0) or not future.result().success:
            raise RuntimeError("filter activation failed before relocalization test")
        if not spin_until(executor, lambda: node.odom_seen, 5.0):
            log.flush()
            raise RuntimeError(f"filter did not initialize; see {log.name}")

        duplicate_init = PoseWithCovarianceStamped()
        duplicate_init.header.frame_id = "map"
        stamp(duplicate_init, node.get_clock().now().nanoseconds)
        duplicate_init.pose.pose.position.x = 999.0
        duplicate_init.pose.pose.orientation.w = 1.0
        node.pose_pub.publish(duplicate_init)
        run_for(executor, 0.05)
        assert abs(node.last_odom_x - 999.0) > 100.0, "duplicate initial pose reset the live filter"

        response = call(executor, node, node.last_imu_ns, False)
        assert not response.success and response.reason == "STATIONARY_CONFIRMATION_REQUIRED", response
        response = call(executor, node, node.last_imu_ns, True)
        assert not response.success and response.reason == "MOTION_DETECTED", response

        node.speed_mps = 0.0
        node.publish_kistler = False
        node.kistler_status = 1
        node.raw_wheel_enabled = False
        run_for(executor, 0.2)
        missing_wheel_scan_stamp = node.get_clock().now().nanoseconds
        publish_scan_result(node, missing_wheel_scan_stamp)
        run_for(executor, 0.05)
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert not response.success and response.reason == "NO_FRESH_VALID_PLANAR_SPEED", response

        node.raw_wheel_enabled = True
        node.wheel_speed_mps = 1.0
        run_for(executor, 0.25)
        moving_scan_stamp = node.get_clock().now().nanoseconds
        publish_scan_result(node, moving_scan_stamp)
        run_for(executor, 0.05)
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert not response.success and response.reason == "MOTION_DETECTED", response

        # Stopping again must not validate the scan taken during motion.
        run_for(executor, 0.15)
        node.wheel_speed_mps = 0.0
        run_for(executor, 0.25)
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert not response.success and response.reason == "NOT_STATIONARY_FROM_SCAN_TO_COMMIT", response

        # The legacy interface has no scan/result identity. Even when stopped,
        # an over-age scan cannot authorize a fresh result.
        slow_scan = node.get_clock().now().nanoseconds
        run_for(executor, 5.1)
        publish_scan_result(node, slow_scan)
        run_for(executor, 0.05)
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert not response.success and response.reason == "NO_NEW_GLOBAL_INIT_SCAN_RESULT", response
        scan_stamp = node.get_clock().now().nanoseconds
        publish_scan_result(node, scan_stamp)
        run_for(executor, 0.05)
        response = call(executor, node, node.get_clock().now().nanoseconds - 6_000_000_000, True)
        assert not response.success and response.reason == "INITIALIZATION_RESULT_STALE_OR_NOT_NEW", response
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert response.success and response.reason == "RELOCALIZED", response
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert not response.success, response

        # Exercise the actual existing global_init output topic as the operator retry trigger.
        run_for(executor, 0.2)
        direct_scan_stamp = node.get_clock().now().nanoseconds
        publish_scan_result(node, direct_scan_stamp)
        run_for(executor, 0.03)
        direct_pose_stamp = node.get_clock().now().nanoseconds
        before_direct_retry = node.last_odom_x
        publish_init_pose(node, direct_pose_stamp, 15.0)
        run_for(executor, 0.15)
        assert abs(node.last_odom_x - 15.0) < 2.0, "fresh global_init output did not reset the filter"

        # Let the committed frontier become LOST, while valid zero planar speed continues.
        run_for(executor, 3.15)
        node.imu_enabled = True
        run_for(executor, 0.03)
        recovery_scan_stamp = node.get_clock().now().nanoseconds
        publish_scan_result(node, recovery_scan_stamp)
        run_for(executor, 0.05)
        response = call(executor, node, node.get_clock().now().nanoseconds, True)
        assert response.success and response.reason == "RELOCALIZED", response
        response = call(executor, node, recovery_scan_stamp, True)
        assert not response.success, response
        print("PASS: EAV25 fresh-wheel static evidence without valid Kistler, service guards, stale result, /initialpose3d retry, duplicate pose, LOST recovery")
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        log.close()


if __name__ == "__main__":
    main()
