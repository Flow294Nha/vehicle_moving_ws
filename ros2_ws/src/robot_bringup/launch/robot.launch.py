"""系统唯一顶层入口。

用法：
    ros2 launch robot_bringup robot.launch.py
    ros2 launch robot_bringup robot.launch.py use_gazebo:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    description_share = get_package_share_directory("robot_description")
    gazebo_share = get_package_share_directory("robot_gazebo")

    use_gazebo = LaunchConfiguration("use_gazebo")
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    auto_reset = LaunchConfiguration("auto_reset")
    collision_reset_enabled = LaunchConfiguration("collision_reset_enabled")

    default_world = os.path.join(gazebo_share, "worlds", "physics_test.world")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gazebo",
                default_value="false",
                description="true 时启动完整 Gazebo 仿真",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="非 Gazebo 模式下是否使用仿真时间",
            ),
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Gazebo 世界文件",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Gazebo 图形界面，服务器测试时设 false",
            ),
            DeclareLaunchArgument(
                "auto_reset",
                default_value="false",
                description="到达目标后是否自动随机复位",
            ),
            DeclareLaunchArgument(
                "collision_reset_enabled",
                default_value="false",
                description="发生轮胎碰撞时是否自动复位",
            ),
            # --- Gazebo contact-physics and canonical execution stack ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_share, "launch", "physics.launch.py")
                ),
                condition=IfCondition(use_gazebo),
                launch_arguments={
                    "world": world,
                    "gui": gui,
                    "nmpc": "true",
                    "active_controller": "nmpc",
                    "auto_reset": auto_reset,
                    "collision_reset_enabled": collision_reset_enabled,
                }.items(),
            ),
            # --- 非 Gazebo 模式只启动骨架 TF 树 ---
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(description_share, "launch", "description.launch.py")
                ),
                condition=UnlessCondition(use_gazebo),
                launch_arguments={"use_sim_time": use_sim_time}.items(),
            ),
        ]
    )
