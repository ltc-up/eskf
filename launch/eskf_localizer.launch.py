"""Start the independent ESKF process and optionally the production AHRS."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start_nodes(context):
    """Build the two node actions after resolving portable launch arguments."""
    param_file = LaunchConfiguration("param_file").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    log_level = LaunchConfiguration("log_level").perform(context)
    cpu_affinity = LaunchConfiguration("cpu_affinity").perform(context).strip()
    namespace = LaunchConfiguration("namespace").perform(context).strip()

    # Match the production CPU set by default, while allowing deployments with
    # different CPU layouts to pass cpu_affinity:=none or another CPU list.
    prefix = []
    if cpu_affinity and cpu_affinity.lower() not in {"none", "off", "false"}:
        prefix = f"taskset -c {cpu_affinity}"

    ros_args = ["--ros-args", "--log-level", log_level]
    common_params = [{"use_sim_time": use_sim_time}]

    start_gate = IfCondition(LaunchConfiguration("start_research_d_pair_gate")).evaluate(context)
    if start_gate:
        marker = Path(get_package_share_directory("eskf_localizer")) / "research_d_pair_gate.enabled"
        gate = Path(get_package_prefix("eskf_localizer")) / "lib" / "eskf_localizer" / "eskf_d_pair_gate"
        if not marker.is_file() or marker.read_text().strip() != "ON" or not gate.is_file():
            raise RuntimeError("D pairing validator is research-only; build with "
                               "-DESKF_BUILD_RESEARCH_D_PAIR_GATE=ON before enabling it.")

    nodes = [
        Node(
            condition=IfCondition(LaunchConfiguration("start_ahrs")),
            package="a2rl_ahrs",
            executable="ahrs_node",
            name="a2rl_ahrs",
            output="screen",
            prefix=prefix,
            parameters=common_params,
            arguments=ros_args,
        ),
    ]
    if start_gate:
        nodes.append(
            Node(
                package="eskf_localizer", executable="eskf_d_pair_gate", namespace=namespace,
                output="screen", prefix=prefix,
                parameters=[{"use_sim_time": use_sim_time,
                             "raw_topic": LaunchConfiguration("research_raw_topic")}],
                arguments=ros_args,
            )
        )
    nodes.append(
        Node(
            package="eskf_localizer",
            executable="eskf_node",
            name="eskf_localizer",
            output="screen",
            namespace=namespace,
            prefix=prefix,
            parameters=[param_file, {"use_sim_time": use_sim_time}],
            arguments=ros_args,
        )
    )
    return nodes


def generate_launch_description():
    default_param_file = str(
        Path(get_package_share_directory("eskf_localizer"))
        / "config"
        / "eskf_localizer.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "param_file",
                default_value=default_param_file,
                description="ESKF ROS parameter YAML file",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock during bag replay",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Optional namespace override; production uses the root namespace",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="ROS log level for AHRS and ESKF",
            ),
            DeclareLaunchArgument(
                "start_ahrs",
                default_value="true",
                description="Disable when AHRS is supplied by the surrounding stack",
            ),
            DeclareLaunchArgument(
                "cpu_affinity",
                default_value="2-11,18-27",
                description="taskset CPU list; use 'none' to disable affinity",
            ),
            DeclareLaunchArgument("start_research_d_pair_gate", default_value="false",
                                  description="Opt-in research build only; not Observer control"),
            DeclareLaunchArgument("research_raw_topic", default_value="/localization/pose_twist_fusion_filter/kinematic_state",
                                  description="Raw Odometry used solely to qualify D"),
            OpaqueFunction(function=_start_nodes),
        ]
    )
