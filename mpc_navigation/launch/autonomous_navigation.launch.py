import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory('mpc_navigation')
    slam_share = get_package_share_directory('simple_slam')
    loc_share = get_package_share_directory('simple_localization')

    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('none', 'slam', 'localization'):
        raise ValueError(
            f"Invalid mode '{mode}'. Choose one of: 'none', 'slam', or 'localization' "
            "(SLAM and Localization are mutually exclusive)."
        )

    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    planner_type = LaunchConfiguration('planner_type').perform(context)
    planar_mode = LaunchConfiguration('planar_mode').perform(context)
    launch_nav = _as_bool(LaunchConfiguration('launch_nav').perform(context))

    points_topic = LaunchConfiguration('points_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    map_path = LaunchConfiguration('map_path').perform(context).strip()

    slam_launch_file = LaunchConfiguration('slam_launch_file').perform(context).strip()
    loc_launch_file = LaunchConfiguration('loc_launch_file').perform(context).strip()

    web_host = LaunchConfiguration('web_host').perform(context)
    slam_web_port = int(LaunchConfiguration('slam_web_port').perform(context))
    nav_web_port = LaunchConfiguration('nav_web_port').perform(context)
    loc_web_port = int(LaunchConfiguration('loc_web_port').perform(context))
    rosbag_dir = LaunchConfiguration('rosbag_dir').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context)

    sim_str = 'true' if use_sim_time else 'false'
    slam_args = [
        f'use_sim_time:={sim_str}',
        f'points_topic:={points_topic}',
        f'imu_topic:={imu_topic}',
    ]
    loc_args = [
        f'use_sim_time:={sim_str}',
        f'points_topic:={points_topic}',
        f'imu_topic:={imu_topic}',
    ]
    if map_path:
        loc_args.append(f'map_path:={map_path}')

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    # 1. Always-on simple_slam WebViewer (:8080)
    slam_web_container = ComposableNodeContainer(
        name='simple_slam_web_viewer_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                package='simple_slam',
                plugin='simple_slam::WebViewer',
                name='simple_slam_web_viewer',
                parameters=[
                    os.path.join(slam_share, 'config', 'web_viewer_param.yaml'),
                    {
                        'use_sim_time': use_sim_time,
                        'web_viewer.host': web_host,
                        'web_viewer.port': slam_web_port,
                        'web_viewer.default_rosbag_dir': rosbag_dir,
                        'web_viewer.default_launch_file': slam_launch_file,
                        'web_viewer.auto_start_launch': slam_launch_file if mode == 'slam' else '',
                        'web_viewer.launch_args': ' '.join(slam_args),
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        ],
        output='screen',
    )

    # 2. Always-on simple_localization WebViewer (:8082)
    loc_web_container = ComposableNodeContainer(
        name='simple_localization_web_viewer_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                package='simple_localization',
                plugin='simple_localization::WebViewer',
                name='simple_localization_web_viewer',
                parameters=[
                    os.path.join(loc_share, 'config', 'web_viewer_param.yaml'),
                    {
                        'use_sim_time': use_sim_time,
                        'web_viewer.host': web_host,
                        'web_viewer.port': loc_web_port,
                        'web_viewer.default_rosbag_dir': rosbag_dir,
                        'web_viewer.default_launch_file': loc_launch_file,
                        'web_viewer.auto_start_launch': loc_launch_file if mode == 'localization' else '',
                        'web_viewer.launch_args': ' '.join(loc_args),
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        ],
        output='screen',
    )

    actions = [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=use_sim_time),
        slam_web_container,
        loc_web_container,
    ]

    # 3. Always-on mpc_navigation stack + WebViewer (:8081)
    if launch_nav:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'mpc_3d.launch.py')),
                launch_arguments={
                    'use_sim_time': sim_str,
                    'robot_type': robot_type,
                    'planner_type': planner_type,
                    'planar_mode': planar_mode,
                    'pointcloud_topic': '/scan_matcher/out_points',
                    'map_pointcloud_topic': '/map_builder/global_map',
                    'global_pointcloud_topic': '/scan_matcher/out_points',
                    'launch_web': 'true',
                    'web_port': nav_web_port,
                    'web_host': web_host,
                    'rosbag_dir': rosbag_dir,
                    'data_log_dir': data_log_dir,
                }.items(),
            )
        )
    else:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'web_viewer.launch.py')),
                launch_arguments={
                    'use_sim_time': sim_str,
                    'robot_type': robot_type,
                    'web_port': nav_web_port,
                    'web_host': web_host,
                    'rosbag_dir': rosbag_dir,
                    'data_log_dir': data_log_dir,
                    'pointcloud_topic': '/scan_matcher/out_points',
                    'map_pointcloud_topic': '/map_builder/global_map',
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='none',
            description="Initial backend mode: 'none' (start from WebViewer), 'slam', or 'localization' (mutually exclusive).",
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'robot_type',
            default_value='ugv',
            description='Robot preset: ugv, ackermann, quadruped, or drone.',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='MPC planner override (ilqr or mppi). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'planar_mode',
            default_value='false',
            description='Enable planar 2D obstacle mode in mpc_navigation.',
        ),
        DeclareLaunchArgument(
            'launch_nav',
            default_value='true',
            description='Launch full mpc_navigation nodes in addition to the 3 always-on WebViewers.',
        ),
        DeclareLaunchArgument('points_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument('imu_topic', default_value='/witmotion/imu'),
        DeclareLaunchArgument(
            'map_path',
            default_value='',
            description='Optional prior map .pcd or directory passed to simple_localization.',
        ),
        DeclareLaunchArgument(
            'slam_launch_file',
            default_value='simple_slam_no_viewer.launch.py',
            description='Default no-viewer launch file managed by simple_slam WebViewer.',
        ),
        DeclareLaunchArgument(
            'loc_launch_file',
            default_value='simple_localization_no_viewer.launch.py',
            description='Default no-viewer launch file managed by simple_localization WebViewer.',
        ),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('loc_web_port', default_value='8082'),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
