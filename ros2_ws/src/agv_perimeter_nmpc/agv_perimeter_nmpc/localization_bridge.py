#!/usr/bin/env python3
"""Expose Gazebo Classic odometry as map-frame AMCL and truth for the handoff task."""

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Empty


class LocalizationBridge(Node):
    def __init__(self):
        super().__init__("perimeter_localization_bridge")
        self.latest = None
        sensor_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.truth_pub = self.create_publisher(
            PoseStamped, "/experiment/truth/robot_a", sensor_qos
        )
        self.amcl_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/amcl_pose", sensor_qos
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_service(
            Empty, "/request_nomotion_update", self._on_update_request
        )
        self.get_logger().info(
            "Simulation localization bridge active: /odom -> /amcl_pose and truth"
        )

    def _on_odom(self, odom):
        self.latest = odom
        self._publish()

    def _on_update_request(self, _request, response):
        self._publish()
        return response

    def _publish(self):
        if self.latest is None:
            return
        stamp = self.latest.header.stamp
        pose = self.latest.pose.pose

        truth = PoseStamped()
        truth.header.stamp = stamp
        truth.header.frame_id = "map"
        truth.pose = pose
        self.truth_pub.publish(truth)

        amcl = PoseWithCovarianceStamped()
        amcl.header.stamp = stamp
        amcl.header.frame_id = "map"
        amcl.pose.pose = pose
        covariance = [0.0] * 36
        covariance[0] = 0.0025
        covariance[7] = 0.0025
        covariance[35] = 0.0025
        amcl.pose.covariance = covariance
        self.amcl_pub.publish(amcl)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
