"""Launch the Gazebo Classic parking scene, NMPC and perimeter task."""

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
    default_world = os.path.join(package_share, "worlds", "perimeter_nmpc.world")
    params_file = os.path.join(package_share, "config", "perimeter_nmpc.yaml")

    side = LaunchConfiguration("side")
    gui = LaunchConfiguration("gui")
    run_task = LaunchConfiguration("run_task")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "side",
                default_value="front",
                description="Exterior staging side: front or rear",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Show the Gazebo Classic client",
            ),
            DeclareLaunchArgument(
                "run_task",
                default_value="true",
                description="Run the one-shot perimeter-to-NMPC task",
            ),
            DeclareLaunchArgument(
                "spawn_x",
                default_value="4.35",
                description="AGV spawn X in the odom/world frame",
            ),
            DeclareLaunchArgument(
                "spawn_y",
                default_value="0.55",
                description="AGV spawn Y in the odom/world frame",
            ),
            DeclareLaunchArgument(
                "spawn_yaw",
                default_value="-2.75",
                description="AGV spawn heading in radians",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    "world": default_world,
                    "gui": gui,
                    "entity_name": "moving_agv",
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_z": "0.015",
                    "spawn_yaw": spawn_yaw,
                    "nmpc": "true",
                    "wait_for_target": "true",
                    "stop_on_solver_failure": "true",
                    "goal_position_tolerance": "0.07",
                    "goal_heading_tolerance": "0.08",
                }.items(),
            ),
            Node(
                package="agv_perimeter_nmpc",
                executable="perimeter_nmpc_task",
                name="perimeter_nmpc_task",
                output="screen",
                condition=IfCondition(run_task),
                parameters=[
                    params_file,
                    {"side": side, "use_sim_time": True},
                ],
            ),
        ]
    )
