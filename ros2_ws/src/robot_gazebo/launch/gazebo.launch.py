"""Legacy planar-motion demo; not part of the canonical contact-physics path."""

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
    wait_for_target = LaunchConfiguration("wait_for_target")
    stop_on_solver_failure = LaunchConfiguration("stop_on_solver_failure")
    goal_position_tolerance = LaunchConfiguration("goal_position_tolerance")
    goal_heading_tolerance = LaunchConfiguration("goal_heading_tolerance")
    nmpc_root = LaunchConfiguration("nmpc_root")
    nmpc_pythonpath = LaunchConfiguration("nmpc_pythonpath")
    entity_name = LaunchConfiguration("entity_name")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    default_world = os.path.join(package_share, "worlds", "wheel_alignment.world")
    params_file = os.path.join(package_share, "config", "simulation.yaml")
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
            # Keep robot_bringup's params_file from leaking into gzserver.
            "params_file": "",
        }.items(),
    )

    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_share, "launch", "description.launch.py")
        ),
        launch_arguments={
            "model_file": "robot_sim.urdf.xacro",
            "use_sim_time": "true",
        }.items(),
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_project_robot",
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

    bridge = Node(
        package="robot_gazebo",
        executable="sim_bridge.py",
        name="sim_bridge",
        output="screen",
        parameters=[
            params_file,
            {"model_name": entity_name},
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
                "wait_for_target": wait_for_target,
                "stop_on_solver_failure": stop_on_solver_failure,
                "goal_position_tolerance": goal_position_tolerance,
                "goal_heading_tolerance": goal_heading_tolerance,
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Gazebo world file",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Set false for a headless server",
            ),
            DeclareLaunchArgument(
                "nmpc",
                default_value="true",
                description="Run the live NMPC feedback controller",
            ),
            DeclareLaunchArgument(
                "wait_for_target",
                default_value="false",
                description="Keep NMPC stopped until /target_pose is received",
            ),
            DeclareLaunchArgument(
                "stop_on_solver_failure",
                default_value="false",
                description="Publish zero actuator commands when IPOPT fails",
            ),
            DeclareLaunchArgument(
                "goal_position_tolerance",
                default_value="0.02",
                description="NMPC reached position tolerance in metres",
            ),
            DeclareLaunchArgument(
                "goal_heading_tolerance",
                default_value="0.05",
                description="NMPC reached heading tolerance in radians",
            ),
            DeclareLaunchArgument(
                "nmpc_root",
                default_value=default_nmpc_root,
                description="Directory containing the nmpc_controller package",
            ),
            DeclareLaunchArgument(
                "nmpc_pythonpath",
                default_value=default_nmpc_pythonpath,
                description="PYTHONPATH containing CasADi and NMPC modules",
            ),
            DeclareLaunchArgument(
                "entity_name",
                default_value="moving_agv",
                description="Gazebo entity name",
            ),
            DeclareLaunchArgument("spawn_x", default_value="4.35"),
            DeclareLaunchArgument("spawn_y", default_value="0.55"),
            DeclareLaunchArgument("spawn_z", default_value="0.015"),
            DeclareLaunchArgument("spawn_yaw", default_value="-2.75"),
            gazebo,
            description,
            spawn_entity,
            bridge,
            nmpc_node,
        ]
    )
