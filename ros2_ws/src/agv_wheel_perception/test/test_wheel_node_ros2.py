import math
import time

from agv_interfaces.msg import DataQuality, TargetPose, WheelDetectionArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

from agv_wheel_perception.wheel_detector_node import WheelDetectorNode


def _make_two_tire_scan(stamp_sec: int) -> LaserScan:
    n = 720
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    dx, dy = np.cos(angles), np.sin(angles)
    ranges = np.full(n, float('inf'), dtype=float)
    # Axle centered at (2.4, 0.0) in base_link, track 1.60 m, tire radius 0.19 m
    for cx, cy, r in ((2.4, 0.8, 0.19), (2.4, -0.8, 0.19)):
        b = dx * cx + dy * cy
        disc = b * b - (cx * cx + cy * cy - r * r)
        hit = disc >= 0.0
        t = b[hit] - np.sqrt(disc[hit])
        ok = (t > 0.1) & (t < 8.0)
        idx = np.where(hit)[0][ok]
        ranges[idx] = np.minimum(ranges[idx], t[ok])

    msg = LaserScan()
    msg.header.stamp.sec = stamp_sec
    msg.header.stamp.nanosec = 0
    msg.header.frame_id = 'laser'
    msg.angle_min = -math.pi
    msg.angle_max = math.pi - (2.0 * math.pi / n)
    msg.angle_increment = 2.0 * math.pi / n
    msg.range_min = 0.10
    msg.range_max = 10.0
    msg.ranges = [float(v) for v in ranges]
    return msg


def test_wheel_detector_node_ros2_contract(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    rclpy.init()
    detector = None
    harness = None
    executor = SingleThreadedExecutor()
    try:
        detector = WheelDetectorNode(
            parameter_overrides=[
                Parameter('publish_target_pose', Parameter.Type.BOOL, True),
                Parameter('confirm_frames', Parameter.Type.INTEGER, 3),
            ]
        )
        harness = Node('wheel_perception_test_harness')

        perception_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        control_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        wheel_msgs: list[WheelDetectionArray] = []
        target_msgs: list[TargetPose] = []

        pub_scan = harness.create_publisher(LaserScan, '/scan', perception_qos)
        pub_odom = harness.create_publisher(Odometry, '/control/odom', control_qos)
        harness.create_subscription(
            WheelDetectionArray, '/perception/wheel_detections', wheel_msgs.append, perception_qos
        )
        harness.create_subscription(
            TargetPose, '/control/target_pose', target_msgs.append, control_qos
        )
        reset_cli = harness.create_client(Trigger, '/perception/reset_axle_lock')

        executor.add_node(detector)
        executor.add_node(harness)

        # Allow DDS graph discovery
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = 1.0
        odom.pose.pose.position.y = -0.5
        odom.pose.pose.orientation.w = 1.0
        pub_odom.publish(odom)
        for _ in range(5):
            executor.spin_once(timeout_sec=0.02)

        for k in range(4):
            pub_scan.publish(_make_two_tire_scan(100 + k))
            deadline = time.monotonic() + 1.0
            while len(wheel_msgs) < k + 1 and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.02)

        assert len(wheel_msgs) >= 3
        last_det = wheel_msgs[-1]
        assert last_det.header.frame_id == 'base_link'
        assert last_det.quality.status == DataQuality.STATUS_GOOD
        assert len(last_det.detections) == 2
        assert [d.wheel.lateral_index for d in last_det.detections] == [-1, 1]
        assert last_det.quality.valid_until.sec >= last_det.header.stamp.sec

        assert len(target_msgs) >= 3
        last_tgt = target_msgs[-1]
        assert last_tgt.header.frame_id == 'odom'
        assert last_tgt.target_frame_id == 'base_link'
        assert last_tgt.quality.status == DataQuality.STATUS_GOOD
        # Expected odom target: (1.0 + 2.4, -0.5 + 0.0) = (3.4, -0.5)
        assert math.hypot(
            last_tgt.target_pose.pose.position.x - 3.4,
            last_tgt.target_pose.pose.position.y - (-0.5),
        ) < 0.02

        # Verify reset service clears tracker lock
        assert reset_cli.wait_for_service(timeout_sec=1.0)
        fut = reset_cli.call_async(Trigger.Request())
        deadline = time.monotonic() + 1.0
        while not fut.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert fut.done()
        assert fut.result().success is True
        assert detector.tracker.locked is False
    finally:
        executor.shutdown()
        if harness is not None:
            harness.destroy_node()
        if detector is not None:
            detector.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
