import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter
from launch_ros.descriptions import ComposableNode


QUADRUPED_FOOTPRINT = "[[0.44, 0.24], [0.36, 0.30], [-0.36, 0.30], [-0.44, 0.24], [-0.44, -0.24], [-0.36, -0.30], [0.36, -0.30], [0.44, -0.24]]"
ACKERMANN_FOOTPRINT = "[[0.74, 0.34], [0.74, -0.34], [-0.20, -0.34], [-0.20, 0.34]]"


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_navigation')
    config_dir = os.path.join(pkg_dir, 'config')
    idx = pkg_dir.find('/install/mpc_navigation/share/mpc_navigation')
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')
    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    planner_type = LaunchConfiguration('planner_type').perform(context)
    planar_mode = LaunchConfiguration('planar_mode').perform(context).lower() in ('true', '1', 'yes')
    pointcloud_topic = LaunchConfiguration('pointcloud_topic').perform(context)
    map_pointcloud_topic = LaunchConfiguration('map_pointcloud_topic').perform(context)
    global_cloud_topic = LaunchConfiguration('global_pointcloud_topic').perform(context)
    if not global_cloud_topic:
        global_cloud_topic = pointcloud_topic

    launch_web = LaunchConfiguration('launch_web').perform(context).lower() in ('true', '1', 'yes')
    web_port = int(LaunchConfiguration('web_port').perform(context))
    web_host = LaunchConfiguration('web_host').perform(context)
    launch_dir = LaunchConfiguration('launch_dir').perform(context)
    rosbag_dir = LaunchConfiguration('rosbag_dir').perform(context)
    data_log_dir = LaunchConfiguration('data_log_dir').perform(context) or os.path.join(ws_dir, 'data_log')

    mpc_override = {
        'use_sim_time': use_sim_time,
        'mpc_path_planner.topic_name.pointcloud': pointcloud_topic,
        'mpc_path_planner.topic_name.map_pointcloud': map_pointcloud_topic,
        'mpc_path_planner.terrain.planar_mode': planar_mode,
    }
    if planner_type:
        mpc_override['mpc_path_planner.planner_type'] = planner_type

    global_override = {
        'use_sim_time': use_sim_time,
        'global_path_planner.topic_name.pointcloud': global_cloud_topic,
        'global_path_planner.topic_name.map_pointcloud': map_pointcloud_topic,
        'global_path_planner.terrain.planar_mode': planar_mode,
    }

    control_override = {
        'use_sim_time': use_sim_time,
        'control.use_3d': not planar_mode,
    }

    sub_goal_override = {
        'use_sim_time': use_sim_time,
        'sub_goal_generator.use_3d': not planar_mode,
    }

    web_override = {
        'use_sim_time': use_sim_time,
        'web_viewer.host': web_host,
        'web_viewer.port': web_port,
        'web_viewer.launch_dir': launch_dir,
        'web_viewer.default_rosbag_dir': rosbag_dir,
        'web_viewer.default_data_log_dir': data_log_dir,
        'web_viewer.topic_name.pointcloud': pointcloud_topic,
        'web_viewer.topic_name.map_pointcloud': map_pointcloud_topic,
        'web_viewer.terrain.enable': True,
        'web_viewer.terrain.planar_mode': planar_mode,
    }

    if planar_mode:
        mpc_override.update({
            'mpc_path_planner.terrain.z_window_below': 0.5,
            'mpc_path_planner.terrain.z_window_above': 1.0,
        })
        global_override.update({
            'global_path_planner.terrain.z_window_below': 0.5,
            'global_path_planner.terrain.z_window_above': 1.0,
        })
        web_override.update({
            'web_viewer.terrain.z_window_below': 0.5,
            'web_viewer.terrain.z_window_above': 1.0,
        })

    if robot_type == 'quadruped':
        mpc_override.update({
            'mpc_path_planner.holonomic': True,
            'mpc_path_planner.motion_model': 'holonomic',
            'mpc_path_planner.min_vel': [-0.45, -0.35, -1.2],
            'mpc_path_planner.max_vel': [0.55, 0.35, 1.2],
            'mpc_path_planner.mpc.weight.state': [25.0, 25.0, 10.0, 200.0, 200.0, 60.0],
            'mpc_path_planner.mpc.weight.control': [8.0, 10.0, 10.0],
            'mpc_path_planner.mpc.weight.terminal': [20.0, 20.0, 10.0, 600.0, 600.0, 100.0],
            'mpc_path_planner.mppi.sigma': [0.09, 0.06, 0.49],
            'mpc_path_planner.terrain.max_slope_deg': 32.0,
            'mpc_path_planner.terrain.max_step_height': 0.20,
            'mpc_path_planner.robot_footprint.shape': 'polygon',
            'mpc_path_planner.robot_footprint.points': QUADRUPED_FOOTPRINT,
        })
        global_override.update({
            'global_path_planner.terrain.max_slope_deg': 32.0,
            'global_path_planner.terrain.max_step_height': 0.20,
            'global_path_planner.robot_footprint.shape': 'polygon',
            'global_path_planner.robot_footprint.points': QUADRUPED_FOOTPRINT,
        })
        control_override.update({
            'control.min_vel': [-0.45, -0.35, -1.2],
            'control.max_vel': [0.55, 0.35, 1.2],
        })
        web_override.update({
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
        mpc_override.update({
            'mpc_path_planner.holonomic': True,
            'mpc_path_planner.motion_model': 'holonomic',
            'mpc_path_planner.min_vel': [-0.6, -0.6, -1.2],
            'mpc_path_planner.max_vel': [0.6, 0.6, 1.2],
            'mpc_path_planner.mpc.weight.state': [20.0, 20.0, 10.0, 200.0, 200.0, 50.0],
            'mpc_path_planner.mpc.weight.control': [8.0, 8.0, 10.0],
            'mpc_path_planner.mpc.weight.terminal': [15.0, 15.0, 10.0, 600.0, 600.0, 100.0],
            'mpc_path_planner.mppi.sigma': [0.12, 0.12, 0.49],
            'mpc_path_planner.terrain.aerial_mode': True,
            'mpc_path_planner.terrain.aerial_clearance_below': 0.35,
            'mpc_path_planner.terrain.aerial_clearance_above': 0.35,
            'mpc_path_planner.terrain.inflation_radius': 0.45,
            'mpc_path_planner.robot_footprint.shape': 'circle',
            'mpc_path_planner.robot_footprint.radius': 0.42,
        })
        global_override.update({
            'global_path_planner.terrain.aerial_mode': True,
            'global_path_planner.terrain.aerial_clearance_below': 0.35,
            'global_path_planner.terrain.aerial_clearance_above': 0.35,
            'global_path_planner.terrain.inflation_radius': 0.45,
            'global_path_planner.robot_footprint.shape': 'circle',
            'global_path_planner.robot_footprint.radius': 0.42,
        })
        control_override.update({
            'control.enable_altitude_control': True,
            'control.default_altitude': 1.2,
            'control.min_vel': [-0.6, -0.6, -1.2],
            'control.max_vel': [0.6, 0.6, 1.2],
            'control.goal.pos_range': 0.30,
        })
        sub_goal_override.update({
            'sub_goal_generator.target_distance': 1.5,
            'sub_goal_generator.adaptive.min_distance': 0.8,
            'sub_goal_generator.adaptive.max_distance': 2.2,
        })
        web_override.update({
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
        mpc_override.update({
            'mpc_path_planner.holonomic': False,
            'mpc_path_planner.motion_model': 'ackermann',
            'mpc_path_planner.ackermann.wheelbase': 0.54,
            'mpc_path_planner.ackermann.max_steer_angle': 0.58,
            'mpc_path_planner.xy_vel_time_constant': 0.05,
            'mpc_path_planner.theta_vel_time_constant': 0.08,
            'mpc_path_planner.min_vel': [-0.40, 0.0, -0.58],
            'mpc_path_planner.max_vel': [0.65, 0.0, 0.58],
            'mpc_path_planner.mpc.terminal_distance': 0.25,
            'mpc_path_planner.mpc.weight.state': [15.0, 0.0, 8.0, 200.0, 200.0, 90.0],
            'mpc_path_planner.mpc.weight.control': [8.0, 1.0, 12.0],
            'mpc_path_planner.mpc.weight.terminal': [15.0, 0.0, 10.0, 600.0, 600.0, 350.0],
            'mpc_path_planner.mppi.sigma': [0.12, 0.0001, 0.12],
            'mpc_path_planner.ilqr.u_diff_weight': 25.0,
            'mpc_path_planner.ilqr.yaw_stop_tol': 0.15,
            'mpc_path_planner.terrain.inflation_radius': 0.40,
            'mpc_path_planner.robot_footprint.shape': 'polygon',
            'mpc_path_planner.robot_footprint.points': ACKERMANN_FOOTPRINT,
        })
        global_override.update({
            'global_path_planner.terrain.inflation_radius': 0.42,
            'global_path_planner.robot_footprint.shape': 'polygon',
            'global_path_planner.robot_footprint.points': ACKERMANN_FOOTPRINT,
        })
        sub_goal_override.update({
            'sub_goal_generator.target_distance': 1.8,
            'sub_goal_generator.adaptive.min_distance': 1.0,
            'sub_goal_generator.adaptive.max_distance': 2.4,
        })
        control_override.update({
            'control.min_vel': [-0.40, 0.0, -1.2],
            'control.max_vel': [0.65, 0.0, 1.2],
            'control.goal.pos_range': 0.30,
            'control.goal.angle_range': 15.0,
        })
        web_override.update({
            'web_viewer.terrain.inflation_radius': 0.40,
            'web_viewer.robot_footprint.shape': 'polygon',
            'web_viewer.robot_footprint.points': ACKERMANN_FOOTPRINT,
        })

    composable_nodes = [
        ComposableNode(
            package='global_path_planner',
            plugin='mpc_navigation::GlobalPathPlanning',
            name='global_path_planner_node',
            parameters=[
                os.path.join(config_dir, 'global_path_planner_param.yaml'),
                global_override,
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='sub_goal_generator',
            plugin='mpc_navigation::SubGoalGenerator',
            name='sub_goal_generator_node',
            parameters=[
                os.path.join(config_dir, 'sub_goal_generator_param.yaml'),
                sub_goal_override,
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='mpc_path_planner',
            plugin='mpc_navigation::MPCPathPlanning',
            name='mpc_path_planner_node',
            parameters=[
                os.path.join(config_dir, 'mpc_path_planner_param.yaml'),
                mpc_override,
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='control',
            plugin='mpc_navigation::Control',
            name='control_node',
            parameters=[
                os.path.join(config_dir, 'control_param.yaml'),
                control_override,
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
        ComposableNode(
            package='twist_switcher',
            plugin='TwistSwitcher',
            name='twist_bridge_node',
            parameters=[
                os.path.join(config_dir, 'twist_switcher_param.yaml'),
                {'use_sim_time': use_sim_time},
            ],
            extra_arguments=[{'use_intra_process_comms': True}],
        ),
    ]

    if launch_web:
        composable_nodes.append(
            ComposableNode(
                package='mpc_navigation',
                plugin='mpc_navigation::WebViewer',
                name='web_viewer',
                parameters=[
                    os.path.join(config_dir, 'web_viewer_param.yaml'),
                    web_override,
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        )

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    container = ComposableNodeContainer(
        name='mpc_navigation_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=composable_nodes,
        output='screen',
    )

    return [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=use_sim_time),
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{'log_dir': data_log_dir, 'use_sim_time': use_sim_time}],
            respawn=True,
        ),
        container,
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
            description='Robot preset: ugv (4WD skid-steer), ackermann (4-wheel Ackermann car), quadruped (holonomic 4-leg), or drone (3D quadrotor).',
        ),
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
        DeclareLaunchArgument(
            'launch_web',
            default_value='false',
            description='Also load WebViewer component into the same component_container_mt.',
        ),
        DeclareLaunchArgument('web_port', default_value='8081'),
        DeclareLaunchArgument('web_host', default_value='0.0.0.0'),
        DeclareLaunchArgument('launch_dir', default_value=''),
        DeclareLaunchArgument('rosbag_dir', default_value='~/rosbag'),
        DeclareLaunchArgument('data_log_dir', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
