import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_navigation')
    config_dir = os.path.join(pkg_dir, 'config')
    idx = pkg_dir.find('/install/mpc_navigation/share/mpc_navigation')
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    planner_type = LaunchConfiguration('planner_type').perform(context)
    launch_web = LaunchConfiguration('launch_web').perform(context).lower() in ('true', '1', 'yes')
    web_port = int(LaunchConfiguration('web_port').perform(context))
    web_host = LaunchConfiguration('web_host').perform(context)
    launch_dir = LaunchConfiguration('launch_dir').perform(context)
    rosbag_dir = LaunchConfiguration('rosbag_dir').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context) or os.path.join(ws_dir, 'data_log')

    mpc_override = {'use_sim_time': use_sim_time}
    if planner_type:
        mpc_override['mpc_path_planner.planner_type'] = planner_type

    composable_nodes = [
        ComposableNode(
            package='scan_to_pointcloud',
            plugin='map_tools::ScanToPointCloud',
            name='scan_to_pointcloud_node',
            parameters=[os.path.join(config_dir, 'scan_to_pointcloud_param.yaml'), {'use_sim_time': use_sim_time}],
        ),
        ComposableNode(
            package='pointcloud_to_grid',
            plugin='map_tools::PointCloudToGrid',
            name='pointcloud_to_grid_node',
            parameters=[os.path.join(config_dir, 'pointcloud_to_grid_param.yaml'), {'use_sim_time': use_sim_time}],
        ),
        ComposableNode(
            package='cost_map',
            plugin='map_tools::CostMap',
            name='cost_map_node',
            parameters=[os.path.join(config_dir, 'cost_map_param.yaml'), {'use_sim_time': use_sim_time}],
        ),
        ComposableNode(
            package='global_path_planner',
            plugin='mpc_navigation::GlobalPathPlanning',
            name='global_path_planner_node',
            parameters=[os.path.join(config_dir, 'global_path_planner_param.yaml'), {'use_sim_time': use_sim_time}],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='sub_goal_generator',
            plugin='mpc_navigation::SubGoalGenerator',
            name='sub_goal_generator_node',
            parameters=[os.path.join(config_dir, 'sub_goal_generator_param.yaml'), {'use_sim_time': use_sim_time}],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='mpc_path_planner',
            plugin='mpc_navigation::MPCPathPlanning',
            name='mpc_path_planner_node',
            parameters=[os.path.join(config_dir, 'mpc_path_planner_param.yaml'), mpc_override],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='control',
            plugin='mpc_navigation::Control',
            name='control_node',
            parameters=[os.path.join(config_dir, 'control_param.yaml'), {'use_sim_time': use_sim_time}],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='twist_switcher',
            plugin='TwistSwitcher',
            name='twist_bridge_node',
            parameters=[os.path.join(config_dir, 'twist_switcher_param.yaml'), {'use_sim_time': use_sim_time}],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
    ]

    if launch_web:
        composable_nodes.append(
            ComposableNode(
                package='mpc_navigation',
                plugin='mpc_navigation::WebViewer',
                name='web_viewer',
                parameters=[
                    os.path.join(config_dir, 'web_viewer_param.yaml'),
                    {
                        'use_sim_time': use_sim_time,
                        'web_viewer.host': web_host,
                        'web_viewer.port': web_port,
                        'web_viewer.default_data_log_dir': data_log_dir,
                        'web_viewer.launch_dir': launch_dir,
                        'web_viewer.default_rosbag_dir': rosbag_dir,
                        'web_viewer.terrain.enable': False,
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )

    container = ComposableNodeContainer(
        name='mpc_navigation_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=composable_nodes,
        output='screen',
    )

    return [
        SetParameter(name='use_sim_time', value=use_sim_time),
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{'log_dir': data_log_dir, 'use_sim_time': use_sim_time}],
            respawn=True,
        ),
        container,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock.',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'launch_web',
            default_value='false',
            description='Also load WebViewer component into the same component_container_mt.',
        ),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('launch_dir', default_value=''),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
