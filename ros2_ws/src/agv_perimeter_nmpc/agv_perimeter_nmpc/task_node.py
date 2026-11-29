#!/usr/bin/env python3
"""Send one perimeter staging pose to NMPC and verify the stopped result."""

import json
import math
from pathlib import Path
import time

from agv_interfaces.msg import DataQuality, TargetPose
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from agv_perimeter_nmpc.geometry import compute_candidate


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def bool_parameter(value):
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def plus_seconds(stamp, seconds):
    total_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    total_ns += int(round(seconds * 1_000_000_000))
    result = type(stamp)()
    result.sec = total_ns // 1_000_000_000
    result.nanosec = total_ns % 1_000_000_000
    return result


class PerimeterNmpcTask(Node):
    """One-shot task: reset NMPC, send a staging target, then report acceptance."""

    def __init__(self):
        super().__init__("perimeter_nmpc_task")

        self.side = str(self.declare_parameter("side", "front").value)
        self.vehicle_x = float(self.declare_parameter("vehicle_x", 2.0).value)
        self.vehicle_y = float(self.declare_parameter("vehicle_y", 0.0).value)
        self.vehicle_yaw = float(self.declare_parameter("vehicle_yaw", 0.0).value)
        self.vehicle_length = float(
            self.declare_parameter("vehicle_length", 4.676).value
        )
        self.vehicle_width = float(
            self.declare_parameter("vehicle_width", 1.848).value
        )
        self.agv_length = float(self.declare_parameter("agv_length", 1.50).value)
        self.agv_width = float(self.declare_parameter("agv_width", 1.28).value)
        self.staging_gap = float(self.declare_parameter("staging_gap", 0.80).value)
        self.position_tolerance = float(
            self.declare_parameter("position_tolerance", 0.15).value
        )
        self.yaw_tolerance = float(
            self.declare_parameter("yaw_tolerance", 0.10).value
        )
        self.stop_linear_tolerance = float(
            self.declare_parameter("stop_linear_tolerance", 0.02).value
        )
        self.stop_angular_tolerance = float(
            self.declare_parameter("stop_angular_tolerance", 0.04).value
        )
        self.timeout_s = float(self.declare_parameter("timeout_s", 120.0).value)
        self.startup_timeout_s = float(
            self.declare_parameter("startup_timeout_s", 20.0).value
        )
        self.solver_failure_grace_s = float(
            self.declare_parameter("solver_failure_grace_s", 0.5).value
        )
        self.target_ttl_s = float(
            self.declare_parameter("target_ttl_s", 1.0).value
        )
        self.target_topic = str(
            self.declare_parameter(
                "target_topic", "/control/target_pose"
            ).value
        )
        self.target_frame_id = str(
            self.declare_parameter("target_frame_id", "base_link").value
        )
        self.odometry_topic = str(
            self.declare_parameter("odometry_topic", "/control/odom").value
        )
        self.legacy_odometry_topic = str(
            self.declare_parameter("legacy_odometry_topic", "/odom").value
        )
        self.legacy_target_topic = str(
            self.declare_parameter("legacy_target_topic", "/target_pose").value
        )
        self.publish_legacy_target = bool_parameter(
            self.declare_parameter("publish_legacy_target", True).value
        )
        self.target_sequence = 0
        output_root = str(
            self.declare_parameter(
                "output_root", "~/.ros/agv_perimeter_nmpc"
            ).value
        )

        self.candidate = compute_candidate(
            self.side,
            self.vehicle_x,
            self.vehicle_y,
            self.vehicle_yaw,
            self.vehicle_length,
            self.vehicle_width,
            self.agv_length,
            self.agv_width,
            self.staging_gap,
        )
        if not self.candidate.footprint_clear:
            raise ValueError("Computed staging footprint intersects the parked vehicle")

        self.output_root = Path(output_root).expanduser().resolve()
        self.output_root.mkdir(parents=True, exist_ok=True)
        run_name = time.strftime("run_%Y%m%dT%H%M%SZ", time.gmtime())
        self.run_dir = self.output_root / run_name
        suffix = 0
        while self.run_dir.exists():
            suffix += 1
            self.run_dir = self.output_root / (run_name + "_%d" % suffix)
        self.run_dir.mkdir(parents=True)

        self.odom = None
        self.odom_wall_time = None
        self.nmpc_reached = False
        self.solver_status = ""
        self.solver_failure_started = None
        self.solver_failure_status = ""
        self.finish_reset_future = None
        self.reset_future = None
        self.phase = "waiting_for_nmpc"
        self.phase_started = time.monotonic()
        self.task_started = time.monotonic()
        self.target_sent = False
        self.last_target_publish = 0.0
        self.report = {
            "task": "vehicle_exterior_staging_to_nmpc",
            "protocol": "humble_gazebo_classic_nmpc_v1",
            "candidate": self.candidate.as_dict(),
            "underbody_entry_commanded": False,
            "task_accepted": False,
        }

        self.create_subscription(Odometry, self.odometry_topic, self._on_odom, 20)
        if (
            self.legacy_odometry_topic
            and self.legacy_odometry_topic != self.odometry_topic
        ):
            self.create_subscription(
                Odometry, self.legacy_odometry_topic, self._on_odom, 20
            )
        self.create_subscription(
            Bool, "/nmpc/reached", self._on_reached, 10
        )
        self.create_subscription(
            String, "/nmpc/solver_status", self._on_solver_status, 10
        )
        self.target_pub = self.create_publisher(
            TargetPose, self.target_topic, 10
        )
        self.legacy_target_pub = None
        if self.publish_legacy_target:
            self.legacy_target_pub = self.create_publisher(
                PoseStamped, self.legacy_target_topic, 10
            )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/perimeter/staging_markers", 10
        )
        self.reset_client = self.create_client(Trigger, "/nmpc/reset")
        self.create_timer(0.10, self._on_timer)
        self.get_logger().info(
            "Perimeter %s target=(%.3f, %.3f, %.3f), output=%s"
            % (
                self.side,
                self.candidate.x,
                self.candidate.y,
                self.candidate.yaw,
                self.run_dir,
            )
        )

    def _on_odom(self, message):
        self.odom = message
        self.odom_wall_time = time.monotonic()

    def _on_reached(self, message):
        self.nmpc_reached = bool(message.data)

    def _on_solver_status(self, message):
        self.solver_status = message.data
        if self.solver_status in (
            "",
            "idle",
            "Solve_Succeeded",
            "Solved_To_Acceptable_Level",
        ):
            self.solver_failure_started = None
            self.solver_failure_status = ""
        elif self.solver_failure_started is None:
            self.solver_failure_started = time.monotonic()
            self.solver_failure_status = self.solver_status

    def _set_phase(self, phase):
        self.phase = phase
        self.phase_started = time.monotonic()

    def _goal_pose(self):
        pose = Pose()
        pose.position.x = self.candidate.x
        pose.position.y = self.candidate.y
        pose.orientation.z = math.sin(self.candidate.yaw / 2.0)
        pose.orientation.w = math.cos(self.candidate.yaw / 2.0)
        return pose

    def _goal_message(self):
        message = TargetPose()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.target_frame_id = self.target_frame_id
        message.sequence = self.target_sequence
        self.target_sequence += 1
        message.valid_until = plus_seconds(
            message.header.stamp, self.target_ttl_s
        )
        message.target_pose.pose = self._goal_pose()
        message.covariance_valid = False
        message.quality.status = DataQuality.STATUS_GOOD
        message.quality.confidence = 1.0
        message.quality.completeness = 1.0
        message.quality.source = "perimeter_nmpc_task"
        message.quality.reason = "computed staging target"
        message.quality.valid_until = message.valid_until
        return message

    def _legacy_goal_message(self):
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.pose = self._goal_pose()
        return message

    def _publish_target(self):
        self.target_pub.publish(self._goal_message())
        if self.legacy_target_pub is not None:
            self.legacy_target_pub.publish(self._legacy_goal_message())

    def _publish_marker(self):
        markers = MarkerArray()

        arrow = Marker()
        arrow.header.stamp = self.get_clock().now().to_msg()
        arrow.header.frame_id = "odom"
        arrow.ns = "perimeter_staging"
        arrow.id = 0
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose = self._goal_pose()
        arrow.pose.position.z = 0.15
        arrow.scale.x = 0.8
        arrow.scale.y = 0.12
        arrow.scale.z = 0.12
        arrow.color.a = 1.0
        arrow.color.g = 0.2 if self.side == "front" else 1.0
        arrow.color.b = 1.0
        markers.markers.append(arrow)
        self.marker_pub.publish(markers)

    def _on_timer(self):
        now = time.monotonic()
        if now - self.task_started > self.timeout_s:
            self._finish("task_timeout")
            return

        if self.phase == "waiting_for_nmpc":
            if (
                self.odom is not None
                and self.odom_wall_time is not None
                and now - self.odom_wall_time <= 0.5
                and self.reset_client.service_is_ready()
            ):
                self.reset_future = self.reset_client.call_async(Trigger.Request())
                self._set_phase("resetting_nmpc")
            elif now - self.phase_started > self.startup_timeout_s:
                self._finish("nmpc_interface_not_ready")
            return

        if self.phase == "resetting_nmpc":
            if self.reset_future is None or not self.reset_future.done():
                return
            try:
                response = self.reset_future.result()
            except Exception as error:
                self._finish("nmpc_reset_exception: %s" % error)
                return
            if response is None or not response.success:
                self._finish("nmpc_reset_rejected")
                return
            self.report["nmpc_reset"] = {
                "success": True,
                "message": response.message,
            }
            self._set_phase("settling_before_target")
            return

        if self.phase == "settling_before_target":
            if now - self.phase_started >= 0.50:
                self._publish_target()
                self._publish_marker()
                self.target_sent = True
                self.last_target_publish = now
                self.report["target_sent_wall_time"] = time.time()
                self.get_logger().info(
                    "Staging target sent to %s" % self.target_topic
                )
                self._set_phase("waiting_for_reached")
            return

        if self.phase == "waiting_for_reached":
            if now - self.last_target_publish >= 0.50:
                self._publish_target()
                self.last_target_publish = now
            if (
                self.solver_failure_started is not None
                and now - self.solver_failure_started >= self.solver_failure_grace_s
            ):
                self._finish(
                    "nmpc_solver_failure: " + self.solver_failure_status
                )
                return
            if not self.nmpc_reached:
                return
            if self.odom is None or now - self.odom_wall_time > 0.5:
                self._finish("reached_without_fresh_odometry")
                return
            self._finish(None)

    def _finish(self, failure):
        if self.phase in ("complete", "failed"):
            return
        self.phase = "failed" if failure else "complete"

        position_error = None
        yaw_error = None
        linear_speed = None
        angular_speed = None
        if self.odom is not None:
            pose = self.odom.pose.pose
            position_error = math.hypot(
                pose.position.x - self.candidate.x,
                pose.position.y - self.candidate.y,
            )
            yaw_error = abs(
                wrap(yaw_from_quaternion(pose.orientation) - self.candidate.yaw)
            )
            twist = self.odom.twist.twist
            linear_speed = math.hypot(twist.linear.x, twist.linear.y)
            angular_speed = abs(twist.angular.z)

        stopped = (
            linear_speed is not None
            and angular_speed is not None
            and linear_speed <= self.stop_linear_tolerance
            and angular_speed <= self.stop_angular_tolerance
        )
        pose_accepted = (
            position_error is not None
            and yaw_error is not None
            and position_error <= self.position_tolerance
            and yaw_error <= self.yaw_tolerance
        )
        self.report.update(
            {
                "phase": self.phase,
                "target_sent": self.target_sent,
                "nmpc_reached": self.nmpc_reached,
                "nmpc_solver_status": self.solver_status,
                "position_error_m": position_error,
                "yaw_error_rad": yaw_error,
                "linear_speed_mps": linear_speed,
                "angular_speed_radps": angular_speed,
                "stopped": stopped,
                "task_accepted": bool(
                    failure is None
                    and self.nmpc_reached
                    and pose_accepted
                    and stopped
                ),
                "limitation": (
                    "Planar geometry and Gazebo controller integration only; "
                    "no NavFn path, dynamic obstacle prediction, or hardware validation."
                ),
            }
        )
        if failure:
            self.report["error"] = failure
        if self.reset_client.service_is_ready():
            self.finish_reset_future = self.reset_client.call_async(
                Trigger.Request()
            )
            self.report["target_cleared_on_finish"] = True
        report_file = self.run_dir / "report.json"
        report_file.write_text(json.dumps(self.report, indent=2), encoding="utf-8")
        result = {
            key: self.report[key]
            for key in (
                "error",
                "task_accepted",
                "nmpc_reached",
                "position_error_m",
                "yaw_error_rad",
                "stopped",
            )
            if key in self.report
        }
        print("SAVED: %s" % report_file, flush=True)
        print("RESULT: %s" % json.dumps(result), flush=True)
        if failure:
            self.get_logger().error(failure)
        else:
            self.get_logger().info("Perimeter-to-NMPC task completed")


def main(args=None):
    rclpy.init(args=args)
    node = PerimeterNmpcTask()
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
