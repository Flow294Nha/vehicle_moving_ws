"""Launch the parked-vehicle scene with on-demand front/rear staging targets."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("agv_perimeter_nmpc")
    physics_launch = os.path.join(
        get_package_share_directory("robot_gazebo"), "launch", "physics.launch.py"
    )
    world = os.path.join(package_share, "worlds", "perimeter_nmpc.world")
    params_file = os.path.join(package_share, "config", "perimeter_nmpc.yaml")

    gui = LaunchConfiguration("gui")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    initial_side = LaunchConfiguration("initial_side")

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument(
                "spawn_x",
                default_value="4.35",
                description="Initial AGV X; it can be dragged after startup",
            ),
            DeclareLaunchArgument("spawn_y", default_value="0.55"),
            DeclareLaunchArgument("spawn_yaw", default_value="-2.75"),
            DeclareLaunchArgument(
                "initial_side",
                default_value="",
                description="Optional startup target: front, rear, or empty",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(physics_launch),
                launch_arguments={
                    "world": world,
                    "gui": gui,
                    "entity_name": "moving_agv",
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_z": "0.015",
                    "spawn_yaw": spawn_yaw,
                    "nmpc": "true",
                    "active_controller": "dwb",
                    "auto_start": "false",
                    "auto_reset": "false",
                    "collision_reset_enabled": "false",
                }.items(),
            ),
            Node(
                package="agv_perimeter_nmpc",
                executable="interactive_staging_target",
                name="perimeter_nmpc_task",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "initial_side": initial_side,
                        "publish_period_s": 0.20,
                        "use_sim_time": True,
                    },
                ],
            ),
        ]
    )
