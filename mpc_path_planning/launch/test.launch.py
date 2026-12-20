import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('mpc_path_planning')
    idx = pkg_dir.find("/install/mpc_path_planning/share/mpc_path_planning")
    ws_dir = pkg_dir[:idx] if idx != -1 else pkg_dir

    planner_type = LaunchConfiguration('planner_type').perform(context)
    mpc_params = [os.path.join(pkg_dir, "config", "mpc_path_planning_param.yaml")]
    if planner_type:
        mpc_params.append({"mpc_path_planning.planner_type": planner_type})

    return [
        SetParameter(name='use_sim_time', value=False),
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
            namespace='',
            output="screen",
            parameters=mpc_params,
            # prefix=['valgrind --tool=callgrind'],
            # prefix=['xterm -e valgrind --tool=callgrind'],
            # prefix=['valgrind --tool=callgrind --dump-instr=yes -v --instr-atstart=no --verbose'],
            respawn=True,
        ),
        Node(
            package='control',
            executable='control',
            namespace='',
            # output="screen",
            # arguments=['--ros-args', '--log-level', 'WARN'],
            parameters=[os.path.join(get_package_share_directory(
                'control'), "config", "control_param.yaml")],
            respawn=True,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(get_package_share_directory(
                    'map_loader'), "launch"), "/map_loader.launch.py"]
            ),
        ),
        Node(
            package='global_path_planning',
            executable='global_path_planning',
            namespace='',
            output="screen",
            parameters=[os.path.join(get_package_share_directory(
                'global_path_planning'), "config", "global_path_planning_param.yaml")],
            # prefix=['valgrind --tool=callgrind'],
            # prefix=['xterm -e valgrind --tool=callgrind'],
            # prefix=['valgrind --tool=callgrind --dump-instr=yes -v --instr-atstart=no --verbose'],
            respawn=True,
        ),
        Node(
            package='sub_goal_generator',
            executable='sub_goal_generator',
            namespace='',
            # output="screen",
            # arguments=['--ros-args', '--log-level', 'WARN'],
            parameters=[os.path.join(get_package_share_directory(
                'sub_goal_generator'), "config", "sub_goal_generator_param.yaml")],
            respawn=True,
        ),
        Node(
            package='cost_map',
            executable='cost_map',
            namespace='',
            # output="screen",
            # arguments=['--ros-args', '--log-level', 'WARN'],
            parameters=[os.path.join(
                pkg_dir, "config", "test_cost_map_param.yaml")],
            respawn=True,
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [os.path.join(pkg_dir, "launch"), "/rviz.launch.py"]
            ),
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=[
                "--x",
                "0.0",
                "--y",
                "0.5",
                "--z",
                "0.0",
                "--yaw",
                "0.0",
                "--pitch",
                "0.0",
                "--roll",
                "0.0",
                "--frame-id",
                "map",
                "--child-frame-id",
                "base_link",
            ],
            # parameters=[{'use_sim_time': True}]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'planner_type',
            default_value='',
            description='Planner type override (e.g. mppi, ilqr). Empty uses YAML setting.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
