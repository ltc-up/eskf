"""I10-P2 external-overlay stack; GlobalInit is intentionally absent."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def _stack(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    eskf_config = LaunchConfiguration("eskf_config").perform(context)
    deskew_config = LaunchConfiguration("deskew_config").perform(context)
    ndt_config = LaunchConfiguration("ndt_config").perform(context)
    ndt_log_dir = LaunchConfiguration("ndt_log_dir").perform(context)
    atomic_topic = LaunchConfiguration("atomic_match_topic").perform(context)

    urdf = os.path.join(get_package_share_directory("a2rl_launch"), "urdf", "a2rl_race.urdf.xacro")
    robot_description = Command(["xacro ", urdf])
    vn_yaml = PathJoinSubstitution([FindPackageShare("vectornav"), "config", "vn_sensor_msgs_sim.yaml"])

    return [
        Node(package="eskf_localizer", executable="eskf_node", name="eskf_localizer",
             parameters=[eskf_config, {"use_sim_time": use_sim_time}], output="screen"),
        Node(package="a2rl_ahrs", executable="ahrs_node", name="ahrs_node",
             parameters=[{"use_sim_time": use_sim_time}], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="robot_state_publisher", parameters=[{"robot_description": robot_description,
             "use_sim_time": use_sim_time}], output="screen"),
        Node(package="vectornav", executable="vn_sensor_msgs_node", name="vn_sensor_msgs",
             parameters=[vn_yaml, {"use_sim_time": use_sim_time}], output="screen"),
        ComposableNodeContainer(
            name="i10p2_lidar_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", output="screen",
            composable_node_descriptions=[ComposableNode(
                package="lidar_ndt", plugin="NDTComponent", name="lidar_ndt",
                parameters=[{"config_file": ndt_config, "log_dir": ndt_log_dir,
                    "use_sim_time": use_sim_time, "publish_atomic_match": True,
                    "atomic_match_topic": atomic_topic}],
                extra_arguments=[{"use_intra_process_comms": True}])]),
        Node(package="lidar_deskew", executable="lidar_deskew_node", name="lidar_deskew",
             parameters=[deskew_config, {"use_sim_time": use_sim_time}], output="screen"),
        TimerAction(period=1.0, actions=[Node(
            package="lidar_deskew", executable="lidar_pose_estimation_node",
            name="lidar_pose_estimation",
            parameters=[deskew_config, {"use_sim_time": use_sim_time}], output="screen")]),
        Node(package="base_observer", executable="base_observer_node", name="base_observer_node",
             parameters=[{"use_ekf": True, "use_ins": False, "use_sim": False,
                 "use_eskf_posterior_velocity": True, "use_sim_time": use_sim_time}], output="screen"),
    ]


def generate_launch_description():
    root = os.path.dirname(os.path.abspath(__file__))
    config = os.path.join(root, "config")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("eskf_config", default_value=os.path.join(config, "eskf_calibrated_fixed.yaml")),
        DeclareLaunchArgument("deskew_config", default_value=os.path.join(config, "loop8_deskew.yaml")),
        DeclareLaunchArgument("ndt_config", default_value=os.path.join(config, "G0_cuda_ndt.yaml")),
        DeclareLaunchArgument("ndt_log_dir", default_value="/tmp/i10p2_ndt"),
        DeclareLaunchArgument("atomic_match_topic", default_value="/localization/lidar_match"),
        OpaqueFunction(function=_stack),
    ])
