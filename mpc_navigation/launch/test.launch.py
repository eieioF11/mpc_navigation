import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_navigation')
    config_dir = os.path.join(pkg_dir, 'config')
    idx = pkg_dir.find('/install/mpc_navigation/share/mpc_navigation')
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    planner_type = LaunchConfiguration('planner_type').perform(context)
    mpc_params = [os.path.join(config_dir, 'mpc_path_planner_param.yaml')]
    if planner_type:
        mpc_params.append({'mpc_path_planner.planner_type': planner_type})

    container = ComposableNodeContainer(
        name='mpc_navigation_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='cost_map',
                plugin='map_tools::CostMap',
                name='cost_map_node',
                parameters=[os.path.join(config_dir, 'test_cost_map_param.yaml')],
            ),
            ComposableNode(
                package='global_path_planner',
                plugin='mpc_navigation::GlobalPathPlanning',
                name='global_path_planner_node',
                parameters=[os.path.join(config_dir, 'global_path_planner_param.yaml')],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='sub_goal_generator',
                plugin='mpc_navigation::SubGoalGenerator',
                name='sub_goal_generator_node',
                parameters=[os.path.join(config_dir, 'sub_goal_generator_param.yaml')],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='mpc_path_planner',
                plugin='mpc_navigation::MPCPathPlanning',
                name='mpc_path_planner_node',
                parameters=mpc_params,
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='control',
                plugin='mpc_navigation::Control',
                name='control_node',
                parameters=[os.path.join(config_dir, 'control_param.yaml')],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='twist_switcher',
                plugin='TwistSwitcher',
                name='twist_bridge_node',
                parameters=[os.path.join(config_dir, 'twist_switcher_param.yaml')],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return [
        SetParameter(name='use_sim_time', value=False),
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{'log_dir': os.path.join(ws_dir, 'data_log')}],
            respawn=True,
        ),
        container,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(get_package_share_directory('map_loader'), 'launch'), '/map_loader.launch.py']
            ),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'rviz.launch.py')),
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0.0', '--y', '0.5', '--z', '0.0',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'map', '--child-frame-id', 'base_link',
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
