import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROBOT_SPECS = {
    'ugv': {
        'world': 'nav_3d_test.sdf',
        'cmd_vel_gz': '/model/nav_robot/cmd_vel',
        'odom_gz': '/model/nav_robot/odometry_3d',
        'tf_gz': '/model/nav_robot/tf_3d',
        'lidar_xyz': ('0.08', '0.0', '0.34'),
        'imu_xyz': ('0.0', '0.0', '0.15'),
    },
    'quadruped': {
        'world': 'nav_3d_quadruped.sdf',
        'cmd_vel_gz': '/model/nav_quadruped/cmd_vel',
        'odom_gz': '/model/nav_quadruped/odometry_3d',
        'tf_gz': '/model/nav_quadruped/tf_3d',
        'lidar_xyz': ('0.06', '0.0', '0.18'),
        'imu_xyz': ('0.0', '0.0', '0.05'),
    },
    'drone': {
        'world': 'nav_3d_drone.sdf',
        'cmd_vel_gz': '/nav_drone/gazebo/command/twist',
        'odom_gz': '/model/nav_drone/odometry_3d',
        'tf_gz': '/model/nav_drone/tf_3d',
        'lidar_xyz': ('0.0', '0.0', '0.095'),
        'imu_xyz': ('0.0', '0.0', '0.02'),
    },
    'ackermann': {
        'world': 'nav_3d_ackermann.sdf',
        'cmd_vel_gz': '/model/nav_ackermann/cmd_vel',
        'odom_gz': '/model/nav_ackermann/odometry_3d',
        'tf_gz': '/model/nav_ackermann/tf_3d',
        'lidar_xyz': ('0.27', '0.0', '0.36'),
        'imu_xyz': ('0.27', '0.0', '0.16'),
    },
}


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_navigation')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    if robot_type not in ROBOT_SPECS:
        robot_type = 'ugv'
    spec = ROBOT_SPECS[robot_type]
    world_file = os.path.join(pkg_dir, 'worlds', spec['world'])

    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    use_nvidia_gpu_arg = LaunchConfiguration('use_nvidia_gpu').perform(context).strip().lower()
    nv_egl_json = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    has_nvidia_gpu = os.path.exists('/dev/nvidiactl') and os.path.exists(nv_egl_json)
    use_nvidia_gpu = (
        has_nvidia_gpu if use_nvidia_gpu_arg == 'auto'
        else (use_nvidia_gpu_arg in ('true', '1', 'yes'))
    )
    publish_gt_tf = LaunchConfiguration('publish_gt_tf').perform(context).lower() in ('true', '1', 'yes')
    publish_sim_map = LaunchConfiguration('publish_sim_map').perform(context).lower() in ('true', '1', 'yes')
    launch_nav = LaunchConfiguration('launch_nav').perform(context).lower() in ('true', '1', 'yes')
    launch_web = LaunchConfiguration('launch_web').perform(context).lower() in ('true', '1', 'yes')
    planner_type = LaunchConfiguration('planner_type').perform(context)
    web_port = LaunchConfiguration('web_port').perform(context)
    web_host = LaunchConfiguration('web_host').perform(context)
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)

    gz_args = f'-r -s --headless-rendering {world_file}' if headless else f'-r {world_file}'

    gz_sim_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )
    if use_nvidia_gpu:
        gz_env_actions = [
            SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
            SetEnvironmentVariable('__VK_LAYER_NV_optimus', 'NVIDIA_only'),
        ]
        if os.path.exists(nv_egl_json):
            gz_env_actions.append(SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', nv_egl_json))
        gz_sim = GroupAction(gz_env_actions + [gz_sim_include])
    else:
        gz_sim = gz_sim_include

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        f"{spec['cmd_vel_gz']}@geometry_msgs/msg/Twist]gz.msgs.Twist",
        f"{spec['odom_gz']}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        '/sim/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    bridge_remaps = [
        (spec['cmd_vel_gz'], '/cmd_vel'),
        (spec['odom_gz'], '/odom'),
        ('/sim/lidar/points', lidar_topic),
        ('/sim/imu', '/imu'),
    ]
    if publish_gt_tf:
        bridge_args.append(f"{spec['tf_gz']}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V")
        bridge_remaps.append((spec['tf_gz'], '/tf'))

    if robot_type == 'quadruped':
        for leg in ('fl', 'fr', 'rl', 'rr'):
            bridge_args.append(f'/quadruped/joint/{leg}_hip/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')
            bridge_args.append(f'/quadruped/joint/{leg}_knee/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double')

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge_3d',
        arguments=bridge_args,
        remappings=bridge_remaps,
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    lx, ly, lz = spec['lidar_xyz']
    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=['--x', lx, '--y', ly, '--z', lz,
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'lidar_link'],
        parameters=[{'use_sim_time': True}],
    )

    ix, iy, iz = spec['imu_xyz']
    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=['--x', ix, '--y', iy, '--z', iz,
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': True}],
    )

    actions = [
        gz_sim,
        bridge_node,
        lidar_tf_node,
        imu_tf_node,
    ]

    if robot_type == 'quadruped':
        actions.append(
            Node(
                package='mpc_navigation',
                executable='quadruped_gait_node.py',
                name='quadruped_gait_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        )

    if publish_sim_map and map_pointcloud_topic:
        actions.append(
            Node(
                package='mpc_navigation',
                executable='sdf_map_cloud_pub.py',
                name='sdf_map_cloud_pub',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'world_file': world_file,
                    'topic': map_pointcloud_topic,
                    'frame_id': 'map',
                    'spacing': 0.14,
                }],
            )
        )

    if launch_nav:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'mpc_3d.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'robot_type': robot_type,
                    'planner_type': planner_type,
                    'pointcloud_topic': lidar_topic,
                    'map_pointcloud_topic': map_pointcloud_topic,
                    'global_pointcloud_topic': lidar_topic,
                    'launch_web': 'true' if launch_web else 'false',
                    'web_port': web_port,
                    'web_host': web_host,
                }.items(),
            )
        )
    elif launch_web:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'web_viewer.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'robot_type': robot_type,
                    'web_port': web_port,
                    'web_host': web_host,
                    'pointcloud_topic': lidar_topic,
                    'map_pointcloud_topic': map_pointcloud_topic,
                }.items(),
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_type',
            default_value='ugv',
            description='Robot to simulate: ugv (4WD skid-steer), ackermann (4-wheel Ackermann car), quadruped (holonomic 4-leg), or drone (3D quadrotor).',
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
            'publish_gt_tf',
            default_value='true',
            description='Publish 3D ground-truth TF (map -> base_link). Set false when using SLAM.',
        ),
        DeclareLaunchArgument(
            'publish_sim_map',
            default_value='true',
            description='Publish static 3D map PointCloud2 sampled from world SDF (set false when SLAM publishes global_map).',
        ),
        DeclareLaunchArgument(
            'launch_nav',
            default_value='true',
            description='Also launch mpc_3d navigation stack.',
        ),
        DeclareLaunchArgument(
            'launch_web',
            default_value='true',
            description='Also launch mpc_navigation Web Viewer.',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='MPC planner override (ilqr or mppi). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'lidar_topic',
            default_value='/scan_matcher/out_points',
            description='ROS 2 PointCloud2 topic name for simulated 3D LiDAR.',
        ),
        DeclareLaunchArgument(
            'map_pointcloud_topic',
            default_value='/map_builder/global_map',
            description='Static/SLAM map PointCloud2 topic fused with live scan.',
        ),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        OpaqueFunction(function=launch_setup),
    ])
