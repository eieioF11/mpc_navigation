import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share_dir = get_package_share_directory('mpc_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_type', default_value='ugv', description='ugv, ackermann, quadruped, or drone'),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'planar_mode',
            default_value='false',
            description='Treat all points in the Z window directly as 2D obstacles (for 2D LiDAR via map_tools::ScanToPointCloud).',
        ),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/scan_matcher/out_points',
            description='Input live PointCloud2 topic for 3D terrain mapping and Web Viewer.',
        ),
        DeclareLaunchArgument(
            'map_pointcloud_topic',
            default_value='/map_builder/global_map',
            description='Static/SLAM map PointCloud2 topic fused with live scan (empty disables).',
        ),
        DeclareLaunchArgument(
            'global_pointcloud_topic',
            default_value='',
            description='Optional separate PointCloud2 topic for global 2.5D planning.',
        ),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('launch_dir', default_value=''),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share_dir, 'launch', 'mpc_3d.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_type': LaunchConfiguration('robot_type'),
                'planner_type': LaunchConfiguration('planner_type'),
                'planar_mode': LaunchConfiguration('planar_mode'),
                'pointcloud_topic': LaunchConfiguration('pointcloud_topic'),
                'map_pointcloud_topic': LaunchConfiguration('map_pointcloud_topic'),
                'global_pointcloud_topic': LaunchConfiguration('global_pointcloud_topic'),
                'launch_web': 'true',
                'web_port': LaunchConfiguration('web_port'),
                'web_host': LaunchConfiguration('web_host'),
                'launch_dir': LaunchConfiguration('launch_dir'),
                'rosbag_dir': LaunchConfiguration('rosbag_dir'),
                'data_log_dir': LaunchConfiguration('data_log_dir'),
            }.items(),
        ),
    ])
