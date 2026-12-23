import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    pkg_dir = get_package_share_directory('mpc_navigation')
    config_dir = os.path.join(pkg_dir, 'config')
    rviz_config_file = os.path.join(pkg_dir, 'rviz', 'test.rviz')

    container = ComposableNodeContainer(
        name='global_planner_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='cost_map',
                plugin='map_tools::CostMap',
                name='cost_map_node',
                parameters=[os.path.join(config_dir, 'cost_map_param.yaml')],
            ),
            ComposableNode(
                package='global_path_planner',
                plugin='mpc_navigation::GlobalPathPlanning',
                name='global_path_planner_node',
                parameters=[os.path.join(config_dir, 'global_path_planner_param.yaml')],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([
        container,
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config_file],
        ),
    ])
