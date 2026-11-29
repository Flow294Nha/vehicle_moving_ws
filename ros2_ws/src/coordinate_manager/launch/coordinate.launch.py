"""Launch fixed coordinate frames and the runtime TF contract checker."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def _require_vector(value, name):
    try:
        values = [float(item) for item in value.split()]
    except ValueError as error:
        raise RuntimeError(f"{name} must contain three numeric values") from error
    if len(values) != 3:
        raise RuntimeError(f"{name} must contain exactly three numeric values")
    if any(not __import__("math").isfinite(item) for item in values):
        raise RuntimeError(f"{name} must contain finite values")
    return values


def _launch_nodes(context):
    share = Path(get_package_share_directory("coordinate_manager"))
    profile_name = LaunchConfiguration("profile").perform(context)
    profile_path = share / "config" / profile_name
    if not profile_path.is_file():
        raise RuntimeError(f"Coordinate profile does not exist: {profile_path}")

    profile = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    frame_prefix = str(profile["frame_prefix"])
    if not frame_prefix or frame_prefix.startswith("/"):
        raise RuntimeError("frame_prefix must be non-empty and must not start with '/'")

    base_link_height = LaunchConfiguration("base_link_height_m").perform(context).strip()
    try:
        base_link_height_m = float(base_link_height)
    except ValueError as error:
        raise RuntimeError(
            "base_link_height_m is unmeasured; pass the measured "
            "base_footprint-to-base_link vertical distance"
        ) from error
    if base_link_height_m <= 0.0:
        raise RuntimeError("base_link_height_m must be greater than zero")

    sensor_settings = profile["sensors"]
    lidar_enabled = bool(sensor_settings["lidar"]["enabled"])
    imu_enabled = bool(sensor_settings["imu"]["enabled"])

    lidar_xyz = LaunchConfiguration("lidar_xyz").perform(context).strip()
    lidar_rpy = LaunchConfiguration("lidar_rpy").perform(context).strip()
    imu_xyz = LaunchConfiguration("imu_xyz").perform(context).strip()
    imu_rpy = LaunchConfiguration("imu_rpy").perform(context).strip()
    if lidar_enabled:
        _require_vector(lidar_xyz, "lidar_xyz")
        _require_vector(lidar_rpy, "lidar_rpy")
    if imu_enabled:
        _require_vector(imu_xyz, "imu_xyz")
        _require_vector(imu_rpy, "imu_rpy")

    xacro_file = share / profile["urdf"]["file"]
    if not xacro_file.is_file():
        raise RuntimeError(f"Coordinate Xacro does not exist: {xacro_file}")
    robot_description = xacro.process_file(
        str(xacro_file),
        mappings={
            "frame_prefix": frame_prefix,
            "base_link_height_m": str(base_link_height_m),
            "imu_enabled": str(imu_enabled).lower(),
            "imu_xyz": imu_xyz if imu_enabled else "0 0 0",
            "imu_rpy": imu_rpy if imu_enabled else "0 0 0",
            "lidar_enabled": str(lidar_enabled).lower(),
            "lidar_xyz": lidar_xyz if lidar_enabled else "0 0 0",
            "lidar_rpy": lidar_rpy if lidar_enabled else "0 0 0",
        },
    ).toprettyxml(indent="  ")

    namespace = LaunchConfiguration("namespace").perform(context).strip()
    if not namespace:
        namespace = str(profile["robot_id"])
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    strict_mode = LaunchConfiguration("strict_mode").perform(context).lower() == "true"
    start_rsp = (
        LaunchConfiguration("start_robot_state_publisher").perform(context).lower() == "true"
    )

    nodes = []
    if start_rsp:
        nodes.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                namespace=namespace,
                output="screen",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": use_sim_time,
                    }
                ],
            )
        )
    nodes.append(
        Node(
            package="coordinate_manager",
            executable="frame_manager",
            name="frame_manager",
            namespace=namespace,
            output="screen",
            parameters=[
                {
                    "profile_file": str(profile_path),
                    "robot_description": robot_description,
                    "strict_mode": strict_mode,
                    "use_sim_time": use_sim_time,
                    "publish_period_s": 0.2,
                }
            ],
        )
    )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile",
                default_value="agv1_frames.yaml",
                description="Vehicle profile from coordinate_manager/config",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="AGV namespace; defaults to the profile robot_id",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the simulation clock when true",
            ),
            DeclareLaunchArgument(
                "start_robot_state_publisher",
                default_value="true",
                description="Start robot_state_publisher for the generated URDF",
            ),
            DeclareLaunchArgument(
                "strict_mode",
                default_value="true",
                description="Gate autonomous motion on the full readiness state",
            ),
            DeclareLaunchArgument(
                "base_link_height_m",
                default_value="UNMEASURED",
                description="Measured vertical distance from base_footprint to base_link",
            ),
            DeclareLaunchArgument(
                "lidar_xyz",
                default_value="UNMEASURED",
                description="Measured base_link-to-lidar translation when lidar_link is enabled",
            ),
            DeclareLaunchArgument(
                "lidar_rpy",
                default_value="UNMEASURED",
                description="Measured base_link-to-lidar rotation when lidar_link is enabled",
            ),
            DeclareLaunchArgument(
                "imu_xyz",
                default_value="UNMEASURED",
                description="Measured base_link-to-imu translation when IMU is enabled",
            ),
            DeclareLaunchArgument(
                "imu_rpy",
                default_value="UNMEASURED",
                description="Measured base_link-to-imu rotation when IMU is enabled",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )
