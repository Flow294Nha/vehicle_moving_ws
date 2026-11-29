"""Start canonical command fanout and one-source feedback selection."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("agv_execution")
    params = os.path.join(share, "config", "execution.yaml")
    mode = LaunchConfiguration("execution_mode")
    active_source = LaunchConfiguration("active_feedback_source")
    active_controller = LaunchConfiguration("active_controller")

    common = {
        "execution_mode": mode,
        "use_sim_time": LaunchConfiguration("use_sim_time"),
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("execution_mode", default_value="sim_only"),
            DeclareLaunchArgument("active_feedback_source", default_value="sim"),
            DeclareLaunchArgument("active_controller", default_value="dwb"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            Node(
                package="agv_execution",
                executable="motion_selector",
                name="agv_motion_selector",
                output="screen",
                parameters=[params, {**common, "active_controller": active_controller}],
            ),
            Node(
                package="agv_execution",
                executable="chassis_kinematics",
                name="agv_chassis_kinematics",
                output="screen",
                parameters=[params, common],
            ),
            Node(
                package="agv_execution",
                executable="command_dispatcher",
                name="agv_command_dispatcher",
                output="screen",
                parameters=[params, common],
            ),
            Node(
                package="agv_execution",
                executable="feedback_selector",
                name="agv_feedback_selector",
                output="screen",
                parameters=[
                    params,
                    {
                        **common,
                        "active_feedback_source": active_source,
                    },
                ],
            ),
        ]
    )
