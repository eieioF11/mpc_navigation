import os
import sys
from glob import glob
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import Node
from launch_ros.actions import ComposableNodeContainer
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_ros.actions


def generate_launch_description():
    pkg_dir = get_package_share_directory('mppi_path_planning')
    idx = pkg_dir.find("/install/mppi_path_planning/share/mppi_path_planning")
    ws_dir = pkg_dir[:idx]
    list = [
        launch_ros.actions.SetParameter(name='use_sim_time', value=False),
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{"log_dir": os.path.join(ws_dir, "data_log")}],
            respawn=True,
        ),
        Node(
            package='mppi_path_planning',
            executable='mppi_path_planning',
            namespace='',
            output="screen",
            parameters=[os.path.join(
                pkg_dir, "config", "mppi_path_planning_param.yaml")],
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

    return LaunchDescription(list)
