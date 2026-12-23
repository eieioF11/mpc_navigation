import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


QUADRUPED_FOOTPRINT = "[[0.44, 0.24], [0.36, 0.30], [-0.36, 0.30], [-0.44, 0.24], [-0.44, -0.24], [-0.36, -0.30], [0.36, -0.30], [0.44, -0.24]]"


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_path_planning')
    idx = pkg_dir.find("/install/mpc_path_planning/share/mpc_path_planning")
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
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

    control_override = {
        "control.use_3d": True,
    }

    sub_goal_override = {
        "sub_goal_generator.use_3d": True,
    }

    if robot_type == 'quadruped':
        mpc_override.update({
            "mpc_path_planning.holonomic": True,
            "mpc_path_planning.min_vel": [-0.45, -0.35, -1.2],
            "mpc_path_planning.max_vel": [0.55, 0.35, 1.2],
            "mpc_path_planning.mpc.weight.state": [25.0, 25.0, 10.0, 200.0, 200.0, 60.0],
            "mpc_path_planning.mpc.weight.control": [8.0, 10.0, 10.0],
            "mpc_path_planning.mpc.weight.terminal": [20.0, 20.0, 10.0, 600.0, 600.0, 100.0],
            "mpc_path_planning.mppi.sigma": [0.45, 0.35, 2.0],
            "mpc_path_planning.terrain.max_slope_deg": 32.0,
            "mpc_path_planning.terrain.max_step_height": 0.20,
            "mpc_path_planning.robot_footprint.shape": "polygon",
            "mpc_path_planning.robot_footprint.points": QUADRUPED_FOOTPRINT,
        })
        global_override.update({
            "global_path_planning.terrain.max_slope_deg": 32.0,
            "global_path_planning.terrain.max_step_height": 0.20,
            "global_path_planning.robot_footprint.shape": "polygon",
            "global_path_planning.robot_footprint.points": QUADRUPED_FOOTPRINT,
        })
        control_override.update({
            "control.min_vel": [-0.45, -0.35, -1.2],
            "control.max_vel": [0.55, 0.35, 1.2],
        })
    elif robot_type == 'drone':
        mpc_override.update({
            "mpc_path_planning.holonomic": True,
            "mpc_path_planning.min_vel": [-0.6, -0.6, -1.2],
            "mpc_path_planning.max_vel": [0.6, 0.6, 1.2],
            "mpc_path_planning.mpc.weight.state": [20.0, 20.0, 10.0, 200.0, 200.0, 50.0],
            "mpc_path_planning.mpc.weight.control": [8.0, 8.0, 10.0],
            "mpc_path_planning.mpc.weight.terminal": [15.0, 15.0, 10.0, 600.0, 600.0, 100.0],
            "mpc_path_planning.mppi.sigma": [0.5, 0.5, 2.0],
            "mpc_path_planning.terrain.aerial_mode": True,
            "mpc_path_planning.terrain.aerial_clearance_below": 0.35,
            "mpc_path_planning.terrain.aerial_clearance_above": 0.35,
            "mpc_path_planning.terrain.inflation_radius": 0.45,
            "mpc_path_planning.robot_footprint.shape": "circle",
            "mpc_path_planning.robot_footprint.radius": 0.42,
        })
        global_override.update({
            "global_path_planning.terrain.aerial_mode": True,
            "global_path_planning.terrain.aerial_clearance_below": 0.35,
            "global_path_planning.terrain.aerial_clearance_above": 0.35,
            "global_path_planning.terrain.inflation_radius": 0.45,
            "global_path_planning.robot_footprint.shape": "circle",
            "global_path_planning.robot_footprint.radius": 0.42,
        })
        control_override.update({
            "control.enable_altitude_control": True,
            "control.default_altitude": 1.2,
            "control.min_vel": [-0.6, -0.6, -1.2],
            "control.max_vel": [0.6, 0.6, 1.2],
            "control.goal.pos_range": 0.30,
        })
        sub_goal_override.update({
            "sub_goal_generator.target_distance": 1.5,
        })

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
                control_override,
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
                sub_goal_override,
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
            'robot_type',
            default_value='ugv',
            description='Robot preset: ugv (4WD skid-steer), quadruped (holonomic 4-leg), or drone (3D quadrotor).',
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
