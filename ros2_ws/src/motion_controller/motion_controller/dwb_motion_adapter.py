"""Convert Nav2/DWB Twist into the canonical WheelCommand proposal."""

import math
import time

from agv_interfaces.msg import ControllerStatus, WheelCommand
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class DwbMotionAdapter(Node):
    def __init__(self):
        super().__init__("dwb_motion_adapter")
        self.wheel_radius = float(
            self.declare_parameter("wheel_radius", 0.04).value
        )
        self.wheel_track = float(
            self.declare_parameter("wheel_track", 0.27).value
        )
        self.max_wheel_velocity = float(
            self.declare_parameter("max_wheel_velocity", 12.0).value
        )
        self.max_steering_velocity = float(
            self.declare_parameter("max_steering_velocity", 0.5).value
        )
        self.command_ttl_s = float(
            self.declare_parameter("command_ttl_s", 0.15).value
        )
        self.twist_timeout_s = float(
            self.declare_parameter("twist_timeout_s", 0.30).value
        )
        if self.wheel_radius <= 0.0 or self.wheel_track <= 0.0:
            raise ValueError("wheel_radius and wheel_track must be positive")
        if self.max_wheel_velocity <= 0.0:
            raise ValueError("max_wheel_velocity must be positive")

        self._twist = None
        self._twist_rx_s = None
        self._state = None
        self._steering_angle = 0.0
        self._sequence = 0
        self._last_command_s = 0.0

        self.command_pub = self.create_publisher(
            WheelCommand, "/control/nav_command", 10
        )
        self.create_subscription(Twist, "cmd_vel", self._on_twist, 10)
        self.create_subscription(
            ControllerStatus,
            "/control/active_controller",
            self._on_state,
            10,
        )
        self.create_subscription(
            JointState, "joint_states", self._on_joints, 20
        )
        self.create_timer(0.05, self._on_timer)
        self.get_logger().info("DWB WheelCommand adapter ready")

    def _on_twist(self, msg):
        if not all(
            math.isfinite(value)
            for value in (msg.linear.x, msg.linear.y, msg.angular.z)
        ):
            return
        self._twist = msg
        self._twist_rx_s = time.monotonic()

    def _on_state(self, msg):
        self._state = msg
        if not self._dwb_active(msg):
            self._twist = None
            self._twist_rx_s = None

    def _on_joints(self, msg):
        try:
            index = msg.name.index("steering_joint")
        except ValueError:
            return
        if index < len(msg.position) and math.isfinite(msg.position[index]):
            self._steering_angle = float(msg.position[index])

    @staticmethod
    def _dwb_active(status):
        return (
            status.state == ControllerStatus.STATE_ACTIVE
            and status.active_controller == ControllerStatus.CONTROLLER_DWB
        )

    def _on_timer(self):
        if self._twist is None or self._state is None:
            return
        if (
            self._twist_rx_s is None
            or time.monotonic() - self._twist_rx_s > self.twist_timeout_s
        ):
            self._twist = None
            return
        if not self._dwb_active(self._state):
            return
        if time.monotonic() - self._last_command_s < 0.01:
            return
        self._last_command_s = time.monotonic()

        linear = float(self._twist.linear.x)
        angular = float(self._twist.angular.z)
        differential = angular * self.wheel_track / 2.0
        left = (linear - differential) / self.wheel_radius
        right = (linear + differential) / self.wheel_radius
        status = WheelCommand.KINEMATICS_OK
        if abs(left) > self.max_wheel_velocity or abs(right) > self.max_wheel_velocity:
            left = clamp(left, -self.max_wheel_velocity, self.max_wheel_velocity)
            right = clamp(right, -self.max_wheel_velocity, self.max_wheel_velocity)
            status = WheelCommand.KINEMATICS_LIMITED

        command = WheelCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.sequence = self._sequence
        self._sequence += 1
        command.switch_id = self._state.switch_id
        command.source_motion_sequence = self._sequence - 1
        command.valid_until = self._plus_duration(
            command.header.stamp, self.command_ttl_s
        )
        command.kinematics_status = status
        command.left_wheel_velocity = left
        command.right_wheel_velocity = right
        command.steering_angle = float(self._steering_angle)
        command.max_steering_velocity = self.max_steering_velocity
        self.command_pub.publish(command)

    @staticmethod
    def _plus_duration(stamp, seconds):
        result = type(stamp)()
        total_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        total_ns += int(seconds * 1_000_000_000)
        result.sec = total_ns // 1_000_000_000
        result.nanosec = total_ns % 1_000_000_000
        return result


def main(args=None):
    rclpy.init(args=args)
    node = DwbMotionAdapter()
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
