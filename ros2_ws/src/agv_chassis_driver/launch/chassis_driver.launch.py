from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('agv_chassis_driver'))
    params_file = str(share / 'config' / 'chassis_driver.yaml')
    transport_mode = LaunchConfiguration('transport_mode')
    serial_port = LaunchConfiguration('serial_port')

    return LaunchDescription([
        DeclareLaunchArgument('transport_mode', default_value='mock'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0'),
        Node(
            package='agv_chassis_driver',
            executable='stm32_chassis_driver',
            name='stm32_chassis_driver',
            output='screen',
            parameters=[
                params_file,
                {
                    'transport_mode': transport_mode,
                    'serial_port': serial_port,
                },
            ],
        ),
    ])
