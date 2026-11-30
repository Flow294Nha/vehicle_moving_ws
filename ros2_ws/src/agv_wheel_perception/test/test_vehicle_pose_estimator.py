import math
import time

from agv_interfaces.msg import (
    DataQuality,
    VehiclePose,
    WheelDetection,
    WheelDetectionArray,
    WheelIdentity,
)
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from agv_wheel_perception.vehicle_pose_estimator import VehiclePoseEstimatorNode


def _make_wheel_array(
    stamp_sec: int,
    left_xy: tuple[float, float],
    right_xy: tuple[float, float],
    status: int = DataQuality.STATUS_GOOD,
    conf: float = 0.92,
) -> WheelDetectionArray:
    arr = WheelDetectionArray()
    arr.header.stamp.sec = stamp_sec
    arr.header.frame_id = 'base_link'
    arr.quality = DataQuality(status=status, confidence=conf, completeness=1.0)
    for lat, (cx, cy) in ((-1, left_xy), (1, right_xy)):
        det = WheelDetection()
        det.wheel = WheelIdentity(instance_id=f'front_{lat}', axle_index=0, lateral_index=lat)
        det.center = Point(x=cx, y=cy, z=0.0)
        det.radius = 0.19
        det.quality = DataQuality(status=status, confidence=conf, completeness=1.0)
        arr.detections.append(det)
    return arr


def test_vehicle_pose_estimator_ros2_contract(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '72')
    rclpy.init()
    estimator = None
    harness = None
    executor = SingleThreadedExecutor()
    try:
        estimator = VehiclePoseEstimatorNode(
            parameter_overrides=[
                Parameter('publish_mission_target', Parameter.Type.BOOL, True),
                Parameter('standoff_distance_m', Parameter.Type.DOUBLE, 0.50),
                Parameter('confirm_frames', Parameter.Type.INTEGER, 3),
            ]
        )
        harness = Node('vehicle_pose_test_harness')

        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        poses: list[VehiclePose] = []
        targets: list[PoseStamped] = []

        pub_wheels = harness.create_publisher(
            WheelDetectionArray, '/perception/wheel_detections', perception_qos
        )
        pub_odom = harness.create_publisher(Odometry, '/control/odom', reliable_qos)
        harness.create_subscription(
            VehiclePose, '/localization/vehicle_pose', poses.append, reliable_qos
        )
        harness.create_subscription(
            PoseStamped, '/mission/target_pose', targets.append, reliable_qos
        )
        reset_cli = harness.create_client(Trigger, '/localization/reset_vehicle_pose')

        executor.add_node(estimator)
        executor.add_node(harness)

        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = 1.0
        odom.pose.pose.position.y = 0.2
        odom.pose.pose.orientation.w = 1.0
        pub_odom.publish(odom)
        for _ in range(5):
            executor.spin_once(timeout_sec=0.02)

        # Invalid input should be rejected cleanly
        pub_wheels.publish(
            _make_wheel_array(10, (2.5, 0.8), (2.5, -0.8), status=DataQuality.STATUS_INVALID, conf=0.0)
        )
        deadline = time.monotonic() + 1.0
        while len(poses) < 1 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert poses[-1].quality.status == DataQuality.STATUS_INVALID
        assert len(targets) == 0

        # 3 good frames -> confirmed STATUS_GOOD and mission target with 0.5 m standoff
        for k in range(3):
            pub_wheels.publish(_make_wheel_array(20 + k, (2.5, 0.8), (2.5, -0.8)))
            deadline = time.monotonic() + 1.0
            while len(poses) < 2 + k and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        deadline = time.monotonic() + 1.0
        while len(targets) < 1 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

        last_pose = poses[-1]
        assert last_pose.header.frame_id == 'odom'
        assert last_pose.child_frame_id == 'vehicle_base_link'
        assert last_pose.quality.status == DataQuality.STATUS_GOOD
        # Axle midpoint in odom: (1.0 + 2.5, 0.2 + 0.0) = (3.5, 0.2), yaw = 0.0
        assert math.hypot(
            last_pose.pose.pose.position.x - 3.5,
            last_pose.pose.pose.position.y - 0.2,
        ) < 0.02

        assert len(targets) >= 1
        last_tgt = targets[-1]
        assert last_tgt.header.frame_id == 'odom'
        # With 0.50 m standoff along -x (yaw=0): target = (3.0, 0.2)
        assert math.hypot(
            last_tgt.pose.position.x - 3.0,
            last_tgt.pose.position.y - 0.2,
        ) < 0.02

        assert reset_cli.wait_for_service(timeout_sec=1.0)
        fut = reset_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 1.0
        while not fut.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert fut.done() and fut.result().success is True
        assert estimator.locked is False
    finally:
        executor.shutdown()
        if harness is not None:
            harness.destroy_node()
        if estimator is not None:
            estimator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
