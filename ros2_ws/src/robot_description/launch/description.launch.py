"""发布 robot_description 并启动 robot_state_publisher。

model_file 用于在硬件骨架模型和 Gazebo 仿真模型之间切换。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    model_file = LaunchConfiguration("model_file")
    steering_offset = LaunchConfiguration("steering_offset")
    max_steering_angle = LaunchConfiguration("max_steering_angle")
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("robot_description"), "urdf", model_file]
    )
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " steering_offset:=",
                steering_offset,
                " max_steering_angle:=",
                max_steering_angle,
            ]
        ),
        value_type=str,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="仿真时置 true",
            ),
            DeclareLaunchArgument(
                "model_file",
                default_value="robot.urdf.xacro",
                description="robot_description/urdf 下的 xacro 文件名",
            ),
            DeclareLaunchArgument(
                "steering_offset",
                default_value="0.15",
                description="驱动轮轴相对底盘中心的纵向偏移",
            ),
            DeclareLaunchArgument(
                "max_steering_angle",
                default_value="0.0",
                description="转向关节绝对角度限制；0 表示连续旋转、不限制角度",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": use_sim_time,
                    }
                ],
            ),
            # 仿真中的活动关节由 gazebo_ros_joint_state_publisher 发布。
        ]
    )
