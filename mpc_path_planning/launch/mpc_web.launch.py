import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    pkg_share_dir = get_package_share_directory('mpc_path_planning')
    web_viewer_param = os.path.join(pkg_share_dir, 'config', 'web_viewer_param.yaml')

    use_3d = LaunchConfiguration('use_3d').perform(context).lower() in ('true', '1', 'yes')
    planner_type = LaunchConfiguration('planner_type').perform(context)
    pointcloud_topic = LaunchConfiguration('pointcloud_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)
    global_pointcloud_topic = LaunchConfiguration('global_pointcloud_topic').perform(context)

    if use_3d:
        nav_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share_dir, 'launch', 'mpc_3d.launch.py')),
            launch_arguments={
                'planner_type': planner_type,
                'pointcloud_topic': pointcloud_topic,
                'map_pointcloud_topic': map_pointcloud_topic,
                'global_pointcloud_topic': global_pointcloud_topic,
            }.items(),
        )
    else:
        nav_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share_dir, 'launch', 'mpc.launch.py')),
            launch_arguments={
                'planner_type': planner_type,
            }.items(),
        )

    web_viewer_node = Node(
        package='mpc_path_planning',
        executable='web_viewer',
        name='web_viewer',
        output='screen',
        parameters=[
            web_viewer_param,
            {
                'web_viewer.host': LaunchConfiguration('web_host'),
                'web_viewer.port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
                'web_viewer.launch_dir': LaunchConfiguration('launch_dir'),
                'web_viewer.default_rosbag_dir': LaunchConfiguration('rosbag_dir'),
                'web_viewer.topic_name.pointcloud': pointcloud_topic,
                'web_viewer.topic_name.map_pointcloud': map_pointcloud_topic,
                'web_viewer.terrain.enable': use_3d,
            },
        ],
    )

    return [
        nav_launch,
        web_viewer_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_3d',
            default_value='true',
            description='Launch 3D (2.5D terrain) navigation if true, otherwise 2D navigation.',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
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
        OpaqueFunction(function=launch_setup),
    ])
