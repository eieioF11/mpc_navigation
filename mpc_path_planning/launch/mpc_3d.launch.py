import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_path_planning')
    idx = pkg_dir.find("/install/mpc_path_planning/share/mpc_path_planning")
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    planner_type = LaunchConfiguration('planner_type').perform(context)
    pointcloud_topic = LaunchConfiguration('pointcloud_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)
    global_cloud_topic = LaunchConfiguration('global_pointcloud_topic').perform(context)
    if not global_cloud_topic:
        global_cloud_topic = pointcloud_topic

    mpc_override = {
        "mpc_path_planning.use_3d_map": True,
        "mpc_path_planning.topic_name.pointcloud": pointcloud_topic,
        "mpc_path_planning.topic_name.map_pointcloud": map_pointcloud_topic,
    }
    if planner_type:
        mpc_override["mpc_path_planning.planner_type"] = planner_type

    global_override = {
        "global_path_planning.use_3d_map": True,
        "global_path_planning.topic_name.pointcloud": global_cloud_topic,
        "global_path_planning.topic_name.map_pointcloud": map_pointcloud_topic,
    }

    return [
        SetParameter(name='use_sim_time', value=use_sim_time),
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{"log_dir": os.path.join(ws_dir, "data_log")}],
            respawn=True,
        ),
        Node(
            package='mpc_path_planning',
            executable='mpc_path_planning',
            name='mpc_path_planning_node',
            namespace='',
            output="screen",
            parameters=[
                os.path.join(pkg_dir, "config", "mpc_path_planning_param.yaml"),
                mpc_override,
            ],
            respawn=True,
        ),
        Node(
            package='control',
            executable='control',
            name='control_node',
            namespace='',
            parameters=[
                os.path.join(get_package_share_directory('control'), "config", "control_param.yaml"),
                {"control.use_3d": True},
            ],
            respawn=True,
        ),
        Node(
            package='global_path_planning',
            executable='global_path_planning',
            name='global_path_planning_node',
            namespace='',
            output="screen",
            parameters=[
                os.path.join(get_package_share_directory('global_path_planning'), "config", "global_path_planning_param.yaml"),
                global_override,
            ],
            respawn=True,
        ),
        Node(
            package='sub_goal_generator',
            executable='sub_goal_generator',
            name='sub_goal_generator_node',
            namespace='',
            parameters=[
                os.path.join(get_package_share_directory('sub_goal_generator'), "config", "sub_goal_generator_param.yaml"),
                {"sub_goal_generator.use_3d": True},
            ],
            respawn=True,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use Gazebo /clock simulation time.',
        ),
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
        ),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value='/scan_matcher/out_points',
            description='Input live PointCloud2 topic for 2.5D terrain mapping.',
        ),
        DeclareLaunchArgument(
            'map_pointcloud_topic',
            default_value='/map_builder/global_map',
            description='Optional static/SLAM map PointCloud2 topic fused with live scan (empty disables).',
        ),
        DeclareLaunchArgument(
            'global_pointcloud_topic',
            default_value='',
            description='Optional separate PointCloud2 topic for global 2.5D planning (defaults to pointcloud_topic).',
        ),
        OpaqueFunction(function=launch_setup),
    ])
