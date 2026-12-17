"""Loop44 real-vehicle stack with current research ESKF and native global init."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _nodes(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    eskf_config = LaunchConfiguration("eskf_config").perform(context)
    deskew_config = LaunchConfiguration("deskew_config").perform(context)
    ndt_config = LaunchConfiguration("ndt_config").perform(context)
    global_init_config = LaunchConfiguration("global_init_config").perform(context)
    start_global_init = LaunchConfiguration("start_global_init").perform(context).lower() == "true"
    start_vectornav = LaunchConfiguration("start_vectornav").perform(context).lower() == "true"
    vectornav_config = LaunchConfiguration("vectornav_config").perform(context)
    ndt_log_dir = LaunchConfiguration("ndt_log_dir").perform(context)

    nodes = [
        Node(package="a2rl_ahrs", executable="ahrs_node", name="a2rl_ahrs",
             parameters=[{"use_sim_time": use_sim_time}], output="screen"),
    ]
    if start_vectornav:
        nodes.append(Node(package="vectornav", executable="vn_sensor_msgs_node", name="vn_sensor_msgs",
                          parameters=[vectornav_config, {"use_sim_time": use_sim_time}], output="screen"))
    if start_global_init:
        nodes.append(Node(package="global_init", executable="global_init", name="global_init_node",
                          parameters=[{"config_file": global_init_config, "use_sim_time": use_sim_time}],
                          output="screen"))
    nodes.extend([
        ComposableNodeContainer(
            name="lidar_ndt_container", namespace="", package="rclcpp_components",
            executable="component_container_mt",
            composable_node_descriptions=[ComposableNode(
                package="lidar_ndt", plugin="NDTComponent", name="ndt_node",
                parameters=[{"config_file": ndt_config, "log_dir": ndt_log_dir,
                             "use_sim_time": use_sim_time}],
                extra_arguments=[{"use_intra_process_comms": True}])],
            additional_env={"GOMP_SPINCOUNT": "100"}, output="screen"),
        Node(package="lidar_deskew", executable="lidar_pose_estimation_node",
             name="lidar_pose_estimation",
             parameters=[deskew_config, {"use_sim_time": use_sim_time}], output="screen"),
        Node(package="lidar_deskew", executable="lidar_deskew_node", name="lidar_deskew",
             parameters=[deskew_config, {"use_sim_time": use_sim_time}], output="screen"),
        Node(package="eskf_localizer", executable="eskf_node", name="eskf_localizer",
             parameters=[eskf_config, {"use_sim_time": use_sim_time}], output="screen"),
    ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("eskf_config"),
        DeclareLaunchArgument("deskew_config"),
        DeclareLaunchArgument("ndt_config"),
        DeclareLaunchArgument("global_init_config"),
        DeclareLaunchArgument("start_global_init", default_value="true"),
        DeclareLaunchArgument("start_vectornav", default_value="false"),
        DeclareLaunchArgument("vectornav_config"),
        DeclareLaunchArgument("ndt_log_dir"),
        OpaqueFunction(function=_nodes),
    ])
