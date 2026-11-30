"""Minimal contact-physics simulation with automatic episode resets."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory("gazebo_ros")
    package_share = get_package_share_directory("robot_gazebo")
    description_share = get_package_share_directory("robot_description")
    nmpc_share = get_package_share_directory("robot_nmpc")

    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    nmpc = LaunchConfiguration("nmpc")
    active_controller = LaunchConfiguration("active_controller")
    auto_start = LaunchConfiguration("auto_start")
    auto_reset = LaunchConfiguration("auto_reset")
    collision_reset_enabled = LaunchConfiguration("collision_reset_enabled")
    randomize_spawn = LaunchConfiguration("randomize_spawn")
    entity_name = LaunchConfiguration("entity_name")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    max_steering_angle = LaunchConfiguration("max_steering_angle")
    target_x = LaunchConfiguration("target_x")
    target_y = LaunchConfiguration("target_y")
    target_yaw = LaunchConfiguration("target_yaw")
    goal_position_tolerance = LaunchConfiguration("goal_position_tolerance")
    goal_heading_tolerance = LaunchConfiguration("goal_heading_tolerance")
    max_episode_duration = LaunchConfiguration("max_episode_duration")
    nmpc_root = LaunchConfiguration("nmpc_root")
    nmpc_pythonpath = LaunchConfiguration("nmpc_pythonpath")

    default_world = os.path.join(package_share, "worlds", "physics_test.world")
    params_file = os.path.join(package_share, "config", "physics.yaml")
    nmpc_params_file = os.path.join(nmpc_share, "config", "nmpc_sim.yaml")
    project_root = Path(get_package_prefix("robot_gazebo")).parent.parent.parent
    default_nmpc_root = str(project_root / "nmpc_study")
    default_nmpc_site_packages = str(
        project_root
        / "nmpc_study"
        / ".venv-linux"
        / "lib"
        / "python3.10"
        / "site-packages"
    )
    existing_pythonpath = os.environ.get("PYTHONPATH", "")
    default_nmpc_pythonpath = default_nmpc_site_packages
    if existing_pythonpath:
        default_nmpc_pythonpath += os.pathsep + existing_pythonpath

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
    dwb_adapter = Node(
        package="motion_controller",
        executable="dwb_motion_adapter",
        name="dwb_motion_adapter",
        output="screen",
        parameters=[
            {
                "wheel_radius": 0.04,
                "wheel_track": 0.27,
                "use_sim_time": True,
            }
        ],
    )

    nmpc_node = Node(
        package="robot_nmpc",
        executable="nmpc_sim_node",
        name="nmpc_sim_node",
        output="screen",
        condition=IfCondition(nmpc),
        additional_env={"PYTHONPATH": nmpc_pythonpath},
        parameters=[
            nmpc_params_file,
            {
                "nmpc_root": nmpc_root,
                "controller_profile": "physics",
                "require_controller_status": True,
                "target_x": target_x,
                "target_y": target_y,
                "target_theta": target_yaw,
                "goal_position_tolerance": goal_position_tolerance,
                "goal_heading_tolerance": goal_heading_tolerance,
            },
        ],
    )
    arbiter = Node(
        package="agv_arbiter",
        executable="arbiter_node",
        name="agv_arbiter",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    mission_manager = Node(
        package="missionmanager",
        executable="mission_manager_node",
        name="mission_manager",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    episode_manager = Node(
        package="robot_gazebo",
        executable="episode_manager.py",
        name="episode_manager",
        output="screen",
        parameters=[
            params_file,
            {
                "model_name": entity_name,
                "auto_start": auto_start,
                "auto_reset": auto_reset,
                "collision_reset_enabled": collision_reset_enabled,
                "randomize_spawn": randomize_spawn,
                "spawn_x": spawn_x,
                "spawn_y": spawn_y,
                "spawn_z": spawn_z,
                "spawn_yaw": spawn_yaw,
                "target_x": target_x,
                "target_y": target_y,
                "target_yaw": target_yaw,
                "max_episode_duration": max_episode_duration,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value=default_world),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("nmpc", default_value="true"),
            DeclareLaunchArgument(
                "active_controller",
                default_value="nmpc",
                description="Initial controller: nmpc or dwb",
            ),
            DeclareLaunchArgument(
                "auto_start",
                default_value="true",
                description="Reset NMPC and publish the initial target at startup",
            ),
            DeclareLaunchArgument(
                "auto_reset",
                default_value="true",
                description="Automatically randomize and reset after each success",
            ),
            DeclareLaunchArgument(
                "collision_reset_enabled",
                default_value="true",
                description="Automatically reset after a robot tire collision",
            ),
            DeclareLaunchArgument(
                "randomize_spawn",
                default_value="false",
                description="Use randomized spawn poses for automatic episodes",
            ),
            DeclareLaunchArgument("entity_name", default_value="moving_agv"),
            DeclareLaunchArgument("spawn_x", default_value="4.35"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.003"),
            DeclareLaunchArgument("spawn_yaw", default_value="3.141592653589793"),
            DeclareLaunchArgument(
                "max_steering_angle",
                default_value="0.0",
                description="转向关节最大绝对角度；0 表示连续旋转、不限制角度",
            ),
            DeclareLaunchArgument("target_x", default_value="3.6"),
            DeclareLaunchArgument("target_y", default_value="0.0"),
            DeclareLaunchArgument(
                "target_yaw", default_value="3.141592653589793"
            ),
            DeclareLaunchArgument(
                "goal_position_tolerance", default_value="0.03"
            ),
            DeclareLaunchArgument(
                "goal_heading_tolerance", default_value="0.06"
            ),
            DeclareLaunchArgument(
                "max_episode_duration",
                default_value="20.0",
                description="Maximum wall-clock time per episode before safety reset",
            ),
            DeclareLaunchArgument("nmpc_root", default_value=default_nmpc_root),
            DeclareLaunchArgument(
                "nmpc_pythonpath", default_value=default_nmpc_pythonpath
            ),
            gazebo,
            description,
            spawn_entity,
            sim_driver,
            dwb_adapter,
            nmpc_node,
            arbiter,
            mission_manager,
            episode_manager,
        ]
    )
