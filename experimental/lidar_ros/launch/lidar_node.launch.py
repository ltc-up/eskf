from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    container = ComposableNodeContainer(
        name="lidar_ndt_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",  # 多线程容器
        composable_node_descriptions=[
            ComposableNode(
                package="lidar_ndt",
                plugin="NDTComponent",
                name="ndt_node",
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                package="lidar_fusion_undistorition",
                plugin="LidarFuisonUndistoritionComponent",
                name="lidar_node",
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
        ],
        # Limit libgomp active spinning between short OpenMP regions.
        # This changes waiting behavior only; it does not change NDT team size
        # or registration computation.
        additional_env={"GOMP_SPINCOUNT": "100"},
        output="screen",
        prefix=["taskset -c 2-11,18-27"],
    )

    return LaunchDescription([container])
