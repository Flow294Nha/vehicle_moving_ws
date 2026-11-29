"""Launch the Humble Nav2 stack with the Gazebo Fortress perimeter scene."""
import json
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAVIGATION_NODES = (
    ('nav2_controller', 'controller_server', (('cmd_vel', 'cmd_vel_nav'),)),
    ('nav2_smoother', 'smoother_server', ()),
    ('nav2_planner', 'planner_server', ()),
    ('nav2_behaviors', 'behavior_server', (('cmd_vel', 'cmd_vel_nav'),)),
    ('nav2_bt_navigator', 'bt_navigator', ()),
    ('nav2_waypoint_follower', 'waypoint_follower', ()),
    ('nav2_velocity_smoother', 'velocity_smoother', (('cmd_vel', 'cmd_vel_nav'),)),
    ('nav2_collision_monitor', 'collision_monitor', ()),
)


def start_truth_bridge(event, _context):
    if event.returncode != 0:
        raise RuntimeError('Gazebo 未能创建外围导航小车。')
    # PosePublisher uses a scoped path based on the installed Gazebo version.
    pose_topics = ('/model/turtlebot3_waffle/pose',
                   '/world/default/model/turtlebot3_waffle/pose')
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        try:
            result = subprocess.run(['ign', 'topic', '-l'], capture_output=True, text=True, timeout=5)
        except subprocess.TimeoutExpired:
            continue
        visible_topics = set(result.stdout.splitlines())
        for topic in pose_topics:
            if topic in visible_topics:
                return [Node(
                    package='ros_gz_bridge', executable='parameter_bridge',
                    name='perimeter_truth_bridge', output='screen',
                    arguments=[f'{topic}@geometry_msgs/msg/PoseStamped[ignition.msgs.Pose'],
                    remappings=[(topic, '/experiment/truth/robot_a')],
                )]
        time.sleep(.2)
    raise RuntimeError('Gazebo 小车已创建，但找不到模型位置话题。')


def generate_launch_description():
    share = Path(get_package_share_directory('agv_perimeter_nav'))
    bringup = Path(get_package_share_directory('nav2_bringup'))
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    params = str(share / 'config/nav2_params.yaml')
    world = str(share / 'worlds/perimeter.sdf')
    start = json.loads((share / 'config/profile.json').read_text())['start']

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch/localization_launch.py')),
        launch_arguments={
            'map': str(share / 'maps/perimeter.yaml'),
            'params_file': params,
            'use_sim_time': 'True',
            'autostart': 'False',
            'use_composition': 'False',
        }.items(),
    )
    navigation = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=[params], remappings=list(remappings))
        for package, name, remappings in NAVIGATION_NODES
    ]
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': False,
                     'node_names': [name for _, name, _ in NAVIGATION_NODES]}],
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch/rviz_launch.py')),
        condition=IfCondition(use_rviz),
    )
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', name='spawn_perimeter_robot',
        arguments=['-world', 'default', '-file', str(share / 'models/robot_a.sdf'),
                   '-name', 'turtlebot3_waffle', '-x', str(start['x']), '-y', str(start['y']),
                   '-z', '0.01', '-Y', str(start['yaw'])],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='True'),
        DeclareLaunchArgument('use_rviz', default_value='False'),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', '-s', '--headless-rendering', world],
            condition=IfCondition(headless), output='screen',
        ),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r', world],
            condition=UnlessCondition(headless), output='screen',
        ),
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=start_truth_bridge)),
        spawn_robot,
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'use_sim_time': True, 'robot_description':
                         (share / 'models/robot_frames.urdf').read_text()}],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='perimeter_bridge', output='screen',
            parameters=[{'config_file': str(share / 'config/bridge.yaml')}],
        ),
        localization,
        *navigation,
        manager,
        rviz,
    ])
