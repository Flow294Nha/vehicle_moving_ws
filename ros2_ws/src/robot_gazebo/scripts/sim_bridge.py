#!/usr/bin/env python3
"""Legacy planar-motion bridge; canonical execution uses sim_chassis_driver.py.

Control path:
  /cmd_wheel (ActuatorCmd) -> wheel angular velocities + steering-rate integration
  /cmd_vel   (Twist)       -> manual wheel-group velocity, useful before NMPC is connected

The wheel velocities are converted to the Twist expected by gazebo_ros_diff_drive.
Steering angle is sent separately with gazebo_ros_joint_pose_trajectory.
Odometry is generated from Gazebo's ground-truth model pose because the stock
differential-drive odometry does not account for a rotating wheel assembly.
"""

import math
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from robot_msgs.msg import ActuatorCmd
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def clamp_steering(value, max_angle):
    return clamp(value, -max_angle, max_angle) if max_angle > 0.0 else value


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SimulationBridge(Node):
    def __init__(self):
        super().__init__("sim_bridge")

        self.model_name = str(self.declare_parameter("model_name", "moving_agv").value)
        self.wheel_radius = float(self.declare_parameter("wheel_radius", 0.05).value)
        self.wheel_track = float(self.declare_parameter("wheel_track", 0.20).value)
        self.steering_offset = float(
            self.declare_parameter("steering_offset", 0.15).value
        )
        self.max_steering_angle = float(
            self.declare_parameter("max_steering_angle", 0.0).value
        )
        self.command_timeout = float(
            self.declare_parameter("command_timeout", 0.25).value
        )
        self.update_rate = float(self.declare_parameter("update_rate", 50.0).value)
        self.odom_frame = str(self.declare_parameter("odom_frame", "odom").value)
        self.base_frame = str(
            self.declare_parameter("base_frame", "base_footprint").value
        )

        if self.wheel_radius <= 0.0 or self.wheel_track <= 0.0:
            raise ValueError("wheel_radius and wheel_track must be positive")

        self.steering_angle = 0.0
        self._last_tick = time.monotonic()
        self._wheel_rx_time = None
        self._twist_rx_time = None
        self._wheel_command = None
        self._manual_twist = Twist()
        self._last_model_state = None
        self._last_steering_sent = None
        self._last_steering_pub_time = 0.0

        self.create_subscription(
            ActuatorCmd, "cmd_wheel", self._on_wheel_command, 10
        )
        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(
            Float64, "sim/steer_angle", self._on_steer_angle, 10
        )
        self.create_subscription(
            ModelStates, "model_states", self._on_model_states, 20
        )

        self.drive_pub = self.create_publisher(Twist, "cmd_drive", 10)
        self.planar_pub = self.create_publisher(Twist, "cmd_planar", 10)
        self.steering_pub = self.create_publisher(
            JointTrajectory, "set_steering_trajectory", 10
        )
        self.odom_pub = self.create_publisher(Odometry, "odom", 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / self.update_rate, self._on_timer)
        self.get_logger().info(
            "Simulation bridge ready: /cmd_wheel, /cmd_vel, /odom and Gazebo TF"
        )

    def _on_wheel_command(self, msg):
        values = (
            msg.left_wheel_rad_s,
            msg.right_wheel_rad_s,
            msg.steering_rad_s,
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning("Ignored non-finite ActuatorCmd")
            return
        self._wheel_command = values
        self._wheel_rx_time = time.monotonic()
        self._twist_rx_time = None

    def _on_cmd_vel(self, msg):
        if not all(
            math.isfinite(value)
            for value in (msg.linear.x, msg.linear.y, msg.angular.z)
        ):
            self.get_logger().warning("Ignored non-finite cmd_vel")
            return
        self._manual_twist = msg
        self._twist_rx_time = time.monotonic()
        self._wheel_rx_time = None

    def _on_steer_angle(self, msg):
        if not math.isfinite(msg.data):
            return
        self.steering_angle = clamp_steering(
            float(msg.data), self.max_steering_angle
        )
        self._publish_steering(force=True)

    def _on_model_states(self, msg):
        try:
            index = msg.name.index(self.model_name)
        except ValueError:
            self._last_model_state = None
            return
        self._last_model_state = (msg.pose[index], msg.twist[index])
        self._publish_odometry(*self._last_model_state)

    def _on_timer(self):
        now = time.monotonic()
        dt = clamp(now - self._last_tick, 0.0, 0.1)
        self._last_tick = now

        wheel_active = (
            self._wheel_command is not None
            and self._wheel_rx_time is not None
            and now - self._wheel_rx_time <= self.command_timeout
        )
        twist_active = (
            self._twist_rx_time is not None
            and now - self._twist_rx_time <= self.command_timeout
        )

        if wheel_active:
            left, right, steering_rate = self._wheel_command
            self.steering_angle = clamp_steering(
                self.steering_angle + steering_rate * dt,
                self.max_steering_angle,
            )
            drive = Twist()
            drive.linear.x = self.wheel_radius * (left + right) / 2.0
            drive.angular.z = self.wheel_radius * (right - left) / self.wheel_track
            self.drive_pub.publish(drive)
            self.planar_pub.publish(
                self._wheel_group_to_planar(
                    left, right, self.steering_angle
                )
            )
        elif twist_active:
            # Nav2 and manual Twist commands use only the planar backend.
            # Applying both plugins would combine two independent motion models.
            self.drive_pub.publish(Twist())
            self.planar_pub.publish(self._manual_twist)
        else:
            self.drive_pub.publish(Twist())
            self.planar_pub.publish(Twist())

        self._publish_steering()

    def _wheel_group_to_planar(self, left, right, delta):
        """Map actuator speeds to the NMPC v1.2 chassis velocity."""
        wheel_linear = self.wheel_radius * (left + right) / 2.0
        differential_yaw_rate = (
            self.wheel_radius * (right - left) / self.wheel_track
        )

        twist = Twist()
        twist.linear.x = wheel_linear * math.cos(delta)
        twist.linear.y = (
            wheel_linear * math.sin(delta)
            - self.steering_offset * differential_yaw_rate
        )
        twist.angular.z = differential_yaw_rate
        return twist

    def _publish_steering(self, force=False):
        now = time.monotonic()
        changed = (
            self._last_steering_sent is None
            or abs(self.steering_angle - self._last_steering_sent) > 1.0e-4
        )
        if not force and (not changed or now - self._last_steering_pub_time < 0.10):
            return

        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        # Gazebo lumps base_link into the canonical base_footprint physics link.
        trajectory.header.frame_id = "base_footprint"
        trajectory.joint_names = ["steering_joint"]

        point = JointTrajectoryPoint()
        point.positions = [self.steering_angle]
        point.velocities = [0.0]
        trajectory.points = [point]
        self.steering_pub.publish(trajectory)
        self._last_steering_sent = self.steering_angle
        self._last_steering_pub_time = now

    def _publish_odometry(self, pose, twist):
        yaw = yaw_from_quaternion(pose.orientation)
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = pose.position.x
        odom.pose.pose.position.y = pose.position.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.twist.twist.linear.x = (
            math.cos(yaw) * twist.linear.x + math.sin(yaw) * twist.linear.y
        )
        odom.twist.twist.linear.y = (
            -math.sin(yaw) * twist.linear.x + math.cos(yaw) * twist.linear.y
        )
        odom.twist.twist.angular.z = twist.angular.z
        self.odom_pub.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = SimulationBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
