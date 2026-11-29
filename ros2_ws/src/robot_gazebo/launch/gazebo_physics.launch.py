"""Start the Gazebo Classic contact-physics AGV model."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory("gazebo_ros")
    package_share = get_package_share_directory("robot_gazebo")
    description_share = get_package_share_directory("robot_description")

    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    entity_name = LaunchConfiguration("entity_name")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    steering_offset = LaunchConfiguration("steering_offset")
    max_steering_angle = LaunchConfiguration("max_steering_angle")
    params_file = os.path.join(package_share, "config", "physics.yaml")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world,
            "gui": gui,
            "pause": "false",
            "server_required": "true",
            "params_file": "",
        }.items(),
    )
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_share, "launch", "description.launch.py")
        ),
        launch_arguments={
            "model_file": "robot_physics.urdf.xacro",
            "use_sim_time": "true",
            "steering_offset": steering_offset,
            "max_steering_angle": max_steering_angle,
        }.items(),
    )
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_physics_robot",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-entity",
            entity_name,
            "-x",
            spawn_x,
            "-y",
            spawn_y,
            "-z",
            spawn_z,
            "-Y",
            spawn_yaw,
        ],
    )
    sim_driver = Node(
        package="robot_gazebo",
        executable="sim_chassis_driver.py",
        name="sim_chassis_driver",
        output="screen",
        parameters=[
            params_file,
            {"model_name": entity_name},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=os.path.join(
                    package_share, "worlds", "physics_test.world"
                ),
            ),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("entity_name", default_value="moving_agv"),
            DeclareLaunchArgument("spawn_x", default_value="4.35"),
            DeclareLaunchArgument("spawn_y", default_value="0.55"),
            DeclareLaunchArgument("spawn_z", default_value="0.03"),
            DeclareLaunchArgument("spawn_yaw", default_value="-2.75"),
            DeclareLaunchArgument("steering_offset", default_value="0.0"),
            DeclareLaunchArgument(
                "max_steering_angle",
                default_value="0.0",
                description="转向关节最大绝对角度；0 表示连续旋转、不限制角度",
            ),
            gazebo,
            description,
            spawn_entity,
            sim_driver,
        ]
    )
