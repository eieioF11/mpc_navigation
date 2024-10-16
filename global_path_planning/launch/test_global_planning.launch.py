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
    pkg_dir = get_package_share_directory('global_path_planning')
    rviz_config_file = os.path.join(pkg_dir, 'rviz','test.rviz')
    list = [
        Node(
            package='cost_map',
            executable='cost_map',
            namespace='',
            parameters=[os.path.join(pkg_dir, "config", "cost_map_param.yaml")],
            respawn=True,
        ),
        Node(
            package='global_path_planning',
            executable='global_path_planning',
            namespace='',
            output="screen",
            parameters=[os.path.join(pkg_dir, "config", "global_path_planning_param.yaml")],
            # prefix=['valgrind --tool=callgrind'],
            # prefix=['xterm -e valgrind --tool=callgrind'],
            # prefix=['valgrind --tool=callgrind --dump-instr=yes -v --instr-atstart=no --verbose'],
            respawn=True,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config_file],
        ),
    ]

    return LaunchDescription(list)