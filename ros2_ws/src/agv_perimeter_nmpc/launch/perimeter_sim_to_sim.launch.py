"""Run the colleague Nav2 stack against the local contact-physics Gazebo scene."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NAVIGATION_NODES = (
    ("nav2_controller", "controller_server", (("cmd_vel", "cmd_vel_nav"),)),
    ("nav2_smoother", "smoother_server", ()),
    ("nav2_planner", "planner_server", ()),
    ("nav2_behaviors", "behavior_server", (("cmd_vel", "cmd_vel_nav"),)),
    ("nav2_bt_navigator", "bt_navigator", ()),
    ("nav2_waypoint_follower", "waypoint_follower", ()),
    (
        "nav2_velocity_smoother",
        "velocity_smoother",
        (("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")),
    ),
)


def generate_launch_description():
    package_share = get_package_share_directory("agv_perimeter_nmpc")
    gazebo_share = get_package_share_directory("robot_gazebo")
    handoff_share = get_package_share_directory("agv_perimeter_nav")
    nav2_share = get_package_share_directory("nav2_bringup")
    execution_share = get_package_share_directory("agv_execution")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    start_gazebo = LaunchConfiguration("start_gazebo")
    start_execution = LaunchConfiguration("start_execution")
    map_yaml = LaunchConfiguration("map_yaml")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    world = os.path.join(gazebo_share, "worlds", "physics_test.world")
    default_map_yaml = os.path.join(package_share, "maps", "physics_test.yaml")
    nav_params = os.path.join(handoff_share, "config", "nav2_params.yaml")
    nav_overrides = os.path.join(
        package_share, "config", "nav2_sim_to_sim_overrides.yaml"
    )
    navigate_once_bt = os.path.join(package_share, "config", "navigate_once.xml")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gazebo_physics.launch.py")
        ),
        condition=IfCondition(start_gazebo),
        launch_arguments={
            "world": world,
            "gui": gui,
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "spawn_yaw": spawn_yaw,
            "steering_offset": "0.15",
        }.items(),
    )
    execution = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(execution_share, "launch", "dual_driver.launch.py")
        ),
        launch_arguments={
            "execution_mode": "sim_only",
            "active_feedback_source": "sim",
            "active_controller": "dwb",
            "use_sim_time": "true",
        }.items(),
        condition=IfCondition(start_execution),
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
        condition=IfCondition(start_execution),
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            {
                "yaml_filename": map_yaml,
                "topic_name": "map",
                "frame_id": "map",
                "use_sim_time": True,
            }
        ],
    )
    localization_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": ["map_server"],
                "use_sim_time": True,
            }
        ],
    )
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="sim_to_sim_map_to_odom",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    navigation = [
        Node(
            package=package,
            executable=name,
            name=name,
            output="screen",
            parameters=[
                nav_params,
                nav_overrides,
                {
                    "use_sim_time": True,
                    **(
                        {"default_nav_to_pose_bt_xml": navigate_once_bt}
                        if name == "bt_navigator"
                        else {}
                    ),
                },
            ],
            remappings=list(remappings),
            arguments=(
                ["--ros-args", "--log-level", "controller_server:=debug"]
                if name == "controller_server"
                else []
            ),
        )
        for package, name, remappings in NAVIGATION_NODES
    ]
    navigation_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": [name for _, name, _ in NAVIGATION_NODES],
                "use_sim_time": True,
            }
        ],
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=IfCondition(rviz),
        output="screen",
        arguments=[
            "-d",
            os.path.join(nav2_share, "rviz", "nav2_default_view.rviz"),
        ],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument(
                "start_gazebo",
                default_value="true",
                description=(
                    "Set false to attach Nav2 to the already running Gazebo "
                    "AGV without respawning it"
                ),
            ),
            DeclareLaunchArgument(
                "start_execution",
                default_value="true",
                description=(
                    "Set false to attach Nav2 to an already running canonical "
                    "Gazebo AGV with its DWB adapter"
                ),
            ),
            DeclareLaunchArgument(
                "map_yaml",
                default_value=default_map_yaml,
                description="Static map matching the running Gazebo world",
            ),
            DeclareLaunchArgument("spawn_x", default_value="3.5"),
            DeclareLaunchArgument("spawn_y", default_value="-2.0"),
            DeclareLaunchArgument("spawn_z", default_value="0.03"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            gazebo,
            execution,
            dwb_adapter,
            map_server,
            localization_manager,
            map_to_odom,
            *navigation,
            navigation_manager,
            rviz_node,
        ]
    )
