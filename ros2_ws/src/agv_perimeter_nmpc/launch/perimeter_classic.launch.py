"""Launch the Humble/Gazebo Classic handoff task without NMPC."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("agv_perimeter_nmpc")
    gazebo_launch = os.path.join(
        get_package_share_directory("robot_gazebo"), "launch", "gazebo.launch.py"
    )
    world = os.path.join(package_share, "worlds", "perimeter_nmpc.world")
    params = os.path.join(package_share, "config", "perimeter_classic.yaml")
    side = LaunchConfiguration("side")
    gui = LaunchConfiguration("gui")
    return LaunchDescription(
        [
            DeclareLaunchArgument("side", default_value="front"),
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    "world": world,
                    "gui": gui,
                    "spawn_x": "4.35",
                    "spawn_y": "0.55",
                    "spawn_z": "0.015",
                    "spawn_yaw": "-2.75",
                    "nmpc": "false",
                }.items(),
            ),
            Node(
                package="agv_perimeter_nmpc",
                executable="perimeter_classic_task",
                name="perimeter_classic_task",
                output="screen",
                parameters=[params, {"side": side, "use_sim_time": True}],
            ),
        ]
    )
