import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_path_planning')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(pkg_dir, 'worlds', 'nav_3d_test.sdf')

    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    publish_gt_tf = LaunchConfiguration('publish_gt_tf').perform(context).lower() in ('true', '1', 'yes')
    publish_sim_map = LaunchConfiguration('publish_sim_map').perform(context).lower() in ('true', '1', 'yes')
    launch_nav = LaunchConfiguration('launch_nav').perform(context).lower() in ('true', '1', 'yes')
    launch_web = LaunchConfiguration('launch_web').perform(context).lower() in ('true', '1', 'yes')
    planner_type = LaunchConfiguration('planner_type').perform(context)
    web_port = LaunchConfiguration('web_port').perform(context)
    web_host = LaunchConfiguration('web_host').perform(context)
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)

    gz_args = f'-r -s {world_file}' if headless else f'-r {world_file}'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/model/nav_robot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/model/nav_robot/odometry_3d@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/sim/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        '/sim/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
    ]
    bridge_remaps = [
        ('/model/nav_robot/cmd_vel', '/cmd_vel'),
        ('/model/nav_robot/odometry_3d', '/odom'),
        ('/sim/lidar/points', lidar_topic),
        ('/sim/imu', '/imu'),
    ]
    if publish_gt_tf:
        bridge_args.append('/model/nav_robot/tf_3d@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        bridge_remaps.append(('/model/nav_robot/tf_3d', '/tf'))

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge_3d',
        arguments=bridge_args,
        remappings=bridge_remaps,
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=['--x', '0.08', '--y', '0.0', '--z', '0.34',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'lidar_link'],
        parameters=[{'use_sim_time': True}],
    )

    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_static_tf',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.15',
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

    if publish_sim_map and map_pointcloud_topic:
        actions.append(
            Node(
                package='mpc_path_planning',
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
                    'planner_type': planner_type,
                    'pointcloud_topic': lidar_topic,
                    'map_pointcloud_topic': map_pointcloud_topic,
                    'global_pointcloud_topic': lidar_topic,
                }.items(),
            )
        )

    if launch_web:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'web_viewer.launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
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
            'headless',
            default_value='false',
            description='Run Gazebo server-only (-s) without GUI.',
        ),
        DeclareLaunchArgument(
            'publish_gt_tf',
            default_value='true',
            description='Publish 3D ground-truth TF (map -> base_link). Set false when using SLAM.',
        ),
        DeclareLaunchArgument(
            'publish_sim_map',
            default_value='true',
            description='Publish static 3D map PointCloud2 sampled from nav_3d_test.sdf (set false when SLAM publishes global_map).',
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
