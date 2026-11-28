"""Manual TF priority and explicit YAML conflict smoke in an isolated domain."""
import os
import subprocess
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def main():
    rclpy.init()
    node = Node('eskf_static_tf_smoke')
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = 'base_link'
    transform.child_frame_id = 'imu_bosch'
    transform.transform.translation.x = 1.565  # 0.1 m away from YAML fallback
    transform.transform.translation.y = 0.172
    transform.transform.translation.z = 0.0403
    transform.transform.rotation.z = 1.0
    broadcaster.sendTransform(transform)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)
    proc = subprocess.Popen([os.environ['ESKF_NODE_BINARY'], '--ros-args',
                             '-r', '__ns:=/eskf_tf_test', '--params-file', os.environ['ESKF_CONFIG']],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        for _ in range(45):
            rclpy.spin_once(node, timeout_sec=0.05)
            if proc.poll() is not None:
                break
    finally:
        proc.terminate()
        output, _ = proc.communicate(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
    assert 'TF/YAML conflict for imu_bosch' in output, output
    assert 'Extrinsic imu_bosch from TF' in output, output
    assert 'Extrinsic kistler from YAML' in output, output
    print('TF_SMOKE_OK tf_priority=true conflict_reported=true yaml_fallback=true')


if __name__ == '__main__':
    main()
