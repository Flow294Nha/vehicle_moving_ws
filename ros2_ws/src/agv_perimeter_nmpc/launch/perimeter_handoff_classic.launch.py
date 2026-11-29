"""Run the colleague's Humble Nav2 handoff task in Gazebo Classic."""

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
    ("nav2_velocity_smoother", "velocity_smoother", (("cmd_vel", "cmd_vel_nav"),)),
    ("nav2_collision_monitor", "collision_monitor", ()),
)


def generate_launch_description():
    package_share = get_package_share_directory("agv_perimeter_nmpc")
    gazebo_share = get_package_share_directory("robot_gazebo")
    handoff_share = get_package_share_directory("agv_perimeter_nav")

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    steering_offset = LaunchConfiguration("steering_offset")

    world = os.path.join(package_share, "worlds", "perimeter_nmpc.world")
    map_yaml = os.path.join(package_share, "maps", "perimeter_nmpc.yaml")
    nav_params = os.path.join(handoff_share, "config", "nav2_params.yaml")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gazebo_physics.launch.py")
        ),
        launch_arguments={
            "world": world,
            "gui": gui,
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "spawn_yaw": spawn_yaw,
            "steering_offset": steering_offset,
        }.items(),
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
        name="perimeter_map_to_odom",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    localization_bridge = Node(
        package="agv_perimeter_nmpc",
        executable="perimeter_localization_bridge",
        name="perimeter_localization_bridge",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    navigation = [
        Node(
            package=package,
            executable=name,
            name=name,
            output="screen",
            parameters=[nav_params, {"use_sim_time": True}],
            remappings=list(remappings),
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
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="4.35"),
            DeclareLaunchArgument("spawn_y", default_value="0.55"),
            DeclareLaunchArgument("spawn_z", default_value="0.02"),
            DeclareLaunchArgument("spawn_yaw", default_value="-2.75"),
            DeclareLaunchArgument("steering_offset", default_value="0.0"),
            gazebo,
            map_server,
            localization_manager,
            map_to_odom,
            localization_bridge,
            *navigation,
            navigation_manager,
            rviz_node,
        ]
    )
