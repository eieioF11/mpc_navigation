import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


QUADRUPED_FOOTPRINT = "[[0.44, 0.24], [0.36, 0.30], [-0.36, 0.30], [-0.44, 0.24], [-0.44, -0.24], [-0.36, -0.30], [0.36, -0.30], [0.44, -0.24]]"
ACKERMANN_FOOTPRINT = "[[0.74, 0.34], [0.74, -0.34], [-0.20, -0.34], [-0.20, 0.34]]"


def launch_setup(context, *args, **kwargs):
    pkg_share_dir = get_package_share_directory('mpc_navigation')
    web_viewer_param = os.path.join(pkg_share_dir, 'config', 'web_viewer_param.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    web_port = int(LaunchConfiguration('web_port').perform(context))
    web_host = LaunchConfiguration('web_host').perform(context)
    launch_dir = LaunchConfiguration('launch_dir').perform(context)
    rosbag_dir = LaunchConfiguration('rosbag_dir').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context)
    pointcloud_topic = LaunchConfiguration('pointcloud_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)
    map_frame_id = LaunchConfiguration('map_frame_id').perform(context)
    goal_topic = LaunchConfiguration('goal_topic').perform(context)
    plugins_config = LaunchConfiguration('plugins_config').perform(context)

    overrides = {
        'use_sim_time': use_sim_time,
        'web_viewer.host': web_host,
        'web_viewer.port': web_port,
        'web_viewer.launch_dir': launch_dir,
        'web_viewer.default_rosbag_dir': rosbag_dir,
        'web_viewer.default_data_log_dir': data_log_dir,
        'web_viewer.plugins_config': plugins_config,
        'web_viewer.map_frame_id': map_frame_id,
        'web_viewer.topic_name.pointcloud': pointcloud_topic,
        'web_viewer.topic_name.map_pointcloud': map_pointcloud_topic,
        'web_viewer.topic_name.goal': goal_topic,
    }

    if robot_type == 'quadruped':
        overrides.update({
            'web_viewer.terrain.max_slope_deg': 32.0,
            'web_viewer.terrain.max_step_height': 0.20,
            'web_viewer.robot_footprint.shape': 'polygon',
            'web_viewer.robot_footprint.points': QUADRUPED_FOOTPRINT,
            'web_viewer.manual_control.holonomic': True,
            'web_viewer.manual_control.max_vx': 0.55,
            'web_viewer.manual_control.max_vy': 0.35,
            'web_viewer.manual_control.max_w': 1.2,
        })
    elif robot_type == 'drone':
        overrides.update({
            'web_viewer.terrain.aerial_mode': True,
            'web_viewer.terrain.aerial_clearance_below': 0.35,
            'web_viewer.terrain.aerial_clearance_above': 0.35,
            'web_viewer.terrain.inflation_radius': 0.45,
            'web_viewer.robot_footprint.shape': 'circle',
            'web_viewer.robot_footprint.radius': 0.42,
            'web_viewer.manual_control.holonomic': True,
            'web_viewer.manual_control.max_vx': 0.6,
            'web_viewer.manual_control.max_vy': 0.6,
            'web_viewer.manual_control.max_vz': 0.6,
            'web_viewer.manual_control.max_w': 1.2,
        })
    elif robot_type == 'ackermann':
        overrides.update({
            'web_viewer.terrain.inflation_radius': 0.40,
            'web_viewer.robot_footprint.shape': 'polygon',
            'web_viewer.robot_footprint.points': ACKERMANN_FOOTPRINT,
        })

    container = ComposableNodeContainer(
        name='web_viewer_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                package='mpc_navigation',
                plugin='mpc_navigation::WebViewer',
                name='web_viewer',
                parameters=[web_viewer_param, overrides],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        ],
        output='screen',
    )

    return [container]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_type', default_value='ugv', description='ugv, ackermann, quadruped, or drone'),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('launch_dir', default_value=''),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        DeclareLaunchArgument('pointcloud_topic', default_value='/scan_matcher/out_points'),
        DeclareLaunchArgument('map_pointcloud_topic', default_value='/map_builder/global_map'),
        DeclareLaunchArgument('map_frame_id', default_value='map'),
        DeclareLaunchArgument('goal_topic', default_value='/goal_pose'),
        DeclareLaunchArgument('plugins_config', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
