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

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('none', 'slam', 'localization'):
        raise ValueError(
            f"Invalid mode '{mode}'. Choose one of: 'none', 'slam', or 'localization' "
            "(SLAM and Localization are mutually exclusive)."
        )

    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    if robot_type not in ('ugv', 'ackermann', 'quadruped', 'drone'):
        robot_type = 'ugv'

    frontend = LaunchConfiguration('frontend').perform(context).strip().lower()
    if frontend not in ('lio', 'scan_matcher'):
        frontend = 'lio'

    planner_type = LaunchConfiguration('planner_type').perform(context)
    headless = LaunchConfiguration('headless').perform(context)
    use_nvidia_gpu = LaunchConfiguration('use_nvidia_gpu').perform(context)
    launch_nav = _as_bool(LaunchConfiguration('launch_nav').perform(context))

    raw_lidar_topic = LaunchConfiguration('raw_lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    map_path = LaunchConfiguration('map_path').perform(context).strip()
    auto_init_at_origin = LaunchConfiguration('auto_init_at_origin').perform(context).strip().lower()

    slam_launch_file = LaunchConfiguration('slam_launch_file').perform(context).strip()
    loc_launch_file = LaunchConfiguration('loc_launch_file').perform(context).strip()

    web_host = LaunchConfiguration('web_host').perform(context)
    slam_web_port = int(LaunchConfiguration('slam_web_port').perform(context))
    nav_web_port = LaunchConfiguration('nav_web_port').perform(context)
    loc_web_port = int(LaunchConfiguration('loc_web_port').perform(context))

    slam_cfg_dir = os.path.join(nav_share, 'config', 'slam3D')

    slam_args = [
        f'robot_type:={robot_type}',
        f'raw_lidar_topic:={raw_lidar_topic}',
        f'imu_topic:={imu_topic}',
    ]
    loc_args = [
        f'robot_type:={robot_type}',
        f'frontend:={frontend}',
        f'raw_lidar_topic:={raw_lidar_topic}',
        f'imu_topic:={imu_topic}',
        f'auto_init_at_origin:={auto_init_at_origin}',
    ]
    if map_path:
        loc_args.append(f'map_path:={map_path}')

    # 1. Gazebo 3D Simulation (GT TF & SDF static map disabled; SLAM or Localization supplies TF & map)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'sim_3d.launch.py')),
        launch_arguments={
            'robot_type': robot_type,
            'headless': headless,
            'use_nvidia_gpu': use_nvidia_gpu,
            'publish_gt_tf': 'false',
            'publish_sim_map': 'false',
            'launch_nav': 'false',
            'launch_web': 'false',
            'lidar_topic': raw_lidar_topic,
            'map_pointcloud_topic': '',
        }.items(),
    )

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    # 2. Always-on simple_slam WebViewer (:8080)
    slam_web_container = ComposableNodeContainer(
        name='simple_slam_web_viewer_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(
                package='simple_slam',
                plugin='simple_slam::WebViewer',
                name='simple_slam_web_viewer',
                parameters=[
                    os.path.join(slam_cfg_dir, 'web_viewer_param.yaml'),
                    {
                        'use_sim_time': True,
                        'web_viewer.host': web_host,
                        'web_viewer.port': slam_web_port,
                        'web_viewer.config_dir': slam_cfg_dir,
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

    # 3. Always-on simple_localization WebViewer (:8082)
    loc_web_container = ComposableNodeContainer(
        name='simple_localization_web_viewer_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(
                package='simple_localization',
                plugin='simple_localization::WebViewer',
                name='simple_localization_web_viewer',
                parameters=[
                    os.path.join(loc_share, 'config', 'web_viewer_param.yaml'),
                    {
                        'use_sim_time': True,
                        'web_viewer.host': web_host,
                        'web_viewer.port': loc_web_port,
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
        SetParameter(name='use_sim_time', value=True),
        sim_launch,
        slam_web_container,
        loc_web_container,
    ]

    # 4. Always-on mpc_navigation 3D Navigation stack + WebViewer (:8081)
    if launch_nav:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'mpc_3d.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'robot_type': robot_type,
                    'planner_type': planner_type,
                    'pointcloud_topic': '/scan_matcher/out_points',
                    'map_pointcloud_topic': '/map_builder/global_map',
                    'global_pointcloud_topic': '/scan_matcher/out_points',
                    'launch_web': 'true',
                    'web_port': nav_web_port,
                    'web_host': web_host,
                }.items(),
            )
        )
    else:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'web_viewer.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'robot_type': robot_type,
                    'web_port': nav_web_port,
                    'web_host': web_host,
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
        DeclareLaunchArgument(
            'robot_type',
            default_value='ugv',
            description='Robot to simulate: ugv, ackermann, quadruped, or drone.',
        ),
        DeclareLaunchArgument(
            'frontend',
            default_value='lio',
            description='Localization odometry frontend: lio (LiDAR+IMU) or scan_matcher (LiDAR only).',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='MPC planner override (ilqr or mppi). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server-only (-s --headless-rendering) without GUI.',
        ),
        DeclareLaunchArgument(
            'use_nvidia_gpu',
            default_value='auto',
            description='Offload Gazebo rendering & gpu_lidar to discrete NVIDIA GPU (auto, true, or false).',
        ),
        DeclareLaunchArgument(
            'launch_nav',
            default_value='true',
            description='Launch full mpc_3d navigation stack in addition to the 3 always-on WebViewers.',
        ),
        DeclareLaunchArgument('raw_lidar_topic', default_value='/sim/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument(
            'map_path',
            default_value='',
            description='Optional prior map .pcd or directory for simple_localization.',
        ),
        DeclareLaunchArgument(
            'auto_init_at_origin',
            default_value='false',
            description='Auto-initialize localization at origin in simulation instead of waiting for PF initial pose.',
        ),
        DeclareLaunchArgument(
            'slam_launch_file',
            default_value='simple_slam_sim_no_viewer.launch.py',
            description='Default no-viewer SLAM launch file for simulation.',
        ),
        DeclareLaunchArgument(
            'loc_launch_file',
            default_value='simple_localization_sim_no_viewer.launch.py',
            description='Default no-viewer Localization launch file for simulation.',
        ),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('slam_web_port', default_value='8080'),
        DeclareLaunchArgument('nav_web_port', default_value='8081'),
        DeclareLaunchArgument('loc_web_port', default_value='8082'),
        OpaqueFunction(function=launch_setup),
    ])
