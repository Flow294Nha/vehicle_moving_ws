from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('agv_wheel_perception'))
    params_file = str(share / 'config' / 'wheel_perception.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    publish_target_pose = LaunchConfiguration('publish_target_pose')
    launch_vehicle_pose_estimator = LaunchConfiguration('launch_vehicle_pose_estimator')
    publish_mission_target = LaunchConfiguration('publish_mission_target')
    standoff_distance_m = LaunchConfiguration('standoff_distance_m')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_target_pose', default_value='false'),
        DeclareLaunchArgument('launch_vehicle_pose_estimator', default_value='true'),
        DeclareLaunchArgument('publish_mission_target', default_value='false'),
        DeclareLaunchArgument('standoff_distance_m', default_value='0.0'),
        Node(
            package='agv_wheel_perception',
            executable='wheel_detector_node',
            name='agv_wheel_perception',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'publish_target_pose': publish_target_pose,
                },
            ],
        ),
        Node(
            package='agv_wheel_perception',
            executable='vehicle_pose_estimator',
            name='agv_vehicle_pose_estimator',
            output='screen',
            condition=IfCondition(launch_vehicle_pose_estimator),
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'publish_mission_target': publish_mission_target,
                    'standoff_distance_m': standoff_distance_m,
                },
            ],
        ),
    ])
