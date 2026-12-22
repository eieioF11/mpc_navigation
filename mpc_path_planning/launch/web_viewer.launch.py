import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share_dir = get_package_share_directory('mpc_path_planning')
    web_viewer_param = os.path.join(pkg_share_dir, 'config', 'web_viewer_param.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false')
    web_port_arg = DeclareLaunchArgument('web_port', default_value='8081')
    web_host_arg = DeclareLaunchArgument('web_host', default_value='0.0.0.0')
    launch_dir_arg = DeclareLaunchArgument('launch_dir', default_value='')
    rosbag_dir_arg = DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag')
    pointcloud_topic_arg = DeclareLaunchArgument('pointcloud_topic', default_value='/scan_matcher/out_points')
    map_pointcloud_topic_arg = DeclareLaunchArgument('map_pointcloud_topic', default_value='/map_builder/global_map')

    web_viewer_node = Node(
        package='mpc_path_planning',
        executable='web_viewer',
        name='web_viewer',
        output='screen',
        parameters=[
            web_viewer_param,
            {
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'web_viewer.host': LaunchConfiguration('web_host'),
                'web_viewer.port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
                'web_viewer.launch_dir': LaunchConfiguration('launch_dir'),
                'web_viewer.default_rosbag_dir': LaunchConfiguration('rosbag_dir'),
                'web_viewer.topic_name.pointcloud': LaunchConfiguration('pointcloud_topic'),
                'web_viewer.topic_name.map_pointcloud': LaunchConfiguration('map_pointcloud_topic'),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        web_port_arg,
        web_host_arg,
        launch_dir_arg,
        rosbag_dir_arg,
        pointcloud_topic_arg,
        map_pointcloud_topic_arg,
        web_viewer_node,
    ])
