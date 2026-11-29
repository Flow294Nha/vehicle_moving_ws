#!/usr/bin/env python3
"""Run the handoff perimeter task on Humble and Gazebo Classic without NMPC."""

import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from agv_perimeter_nmpc.geometry import compute_candidate
from agv_perimeter_nmpc.planner import plan_path


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


class PerimeterClassicTask(Node):
    def __init__(self):
        super().__init__("perimeter_classic_task")
        self.side = str(self.declare_parameter("side", "front").value)
        self.vehicle_x = float(self.declare_parameter("vehicle_x", -0.888).value)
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
        self.align_position_switch = float(
            self.declare_parameter("align_position_switch", 0.12).value
        )
        self.align_yaw_tolerance = float(
            self.declare_parameter("align_yaw_tolerance", 0.08).value
        )
        self.settle_time_s = float(
            self.declare_parameter("settle_time_s", 0.60).value
        )
        self.timeout_s = float(self.declare_parameter("timeout_s", 120.0).value)
        output_root = str(
            self.declare_parameter(
                "output_root", "~/.ros/agv_perimeter_classic"
            ).value
        )
        self.profile = {
            "vehicle": {
                "x": self.vehicle_x,
                "y": self.vehicle_y,
                "yaw": self.vehicle_yaw,
                "length": self.vehicle_length,
                "width": self.vehicle_width,
            },
            "agv": {"length": self.agv_length, "width": self.agv_width},
            "staging_gap": self.staging_gap,
        }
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
            raise ValueError("Staging footprint intersects the parked vehicle")

        self.output_root = Path(output_root).expanduser().resolve()
        self.output_root.mkdir(parents=True, exist_ok=True)
        run_name = time.strftime("run_%Y%m%dT%H%M%SZ", time.gmtime())
        self.run_dir = self.output_root / run_name
        suffix = 0
        while self.run_dir.exists():
            suffix += 1
            self.run_dir = self.output_root / ("%s_%d" % (run_name, suffix))
        self.run_dir.mkdir(parents=True)

        self.odom = None
        self.odom_wall_time = None
        self.plan = None
        self.phase = "waiting_for_odometry"
        self.phase_started = time.monotonic()
        self.task_started = self.phase_started
        self.last_debug = self.phase_started
        self.report = {
            "task": "vehicle_exterior_staging_classic_adapter",
            "protocol": "humble_gazebo_classic_without_nmpc_v1",
            "candidate": self.candidate.as_dict(),
            "underbody_entry_commanded": False,
            "task_accepted": False,
        }
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.command_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.steer_pub = self.create_publisher(Float64, "/sim/steer_angle", 10)
        self.create_timer(0.05, self._on_timer)
        self.get_logger().info(
            "Classic perimeter %s target=(%.3f, %.3f, %.3f), output=%s"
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

    def _set_phase(self, phase):
        self.phase = phase
        self.phase_started = time.monotonic()

    def _pose(self):
        pose = self.odom.pose.pose
        return (
            pose.position.x,
            pose.position.y,
            yaw_from_quaternion(pose.orientation),
        )

    def _command(self, linear=0.0, angular=0.0):
        message = Twist()
        message.linear.x = float(linear)
        message.angular.z = float(angular)
        self.command_pub.publish(message)
        steering = Float64()
        steering.data = 0.0
        self.steer_pub.publish(steering)

    def _on_timer(self):
        now = time.monotonic()
        if now - self.task_started > self.timeout_s:
            self._finish("task_timeout")
            return

        if self.phase == "waiting_for_odometry":
            if self.odom is not None and now - self.odom_wall_time <= 0.5:
                self._command()
                self._set_phase("planning")
            return

        if self.phase == "planning":
            try:
                self.plan = plan_path(
                    self.profile,
                    self._pose(),
                    (self.candidate.x, self.candidate.y),
                    clearance=max(self.agv_length, self.agv_width) * 0.5 + 0.05,
                )
            except Exception as error:
                self._finish("planning_failed: %s" % error)
                return
            self.report["plan"] = self.plan.as_dict()
            (self.run_dir / "plan.json").write_text(
                json.dumps(self.report["plan"], indent=2), encoding="utf-8"
            )
            self.get_logger().info(
                "Path selected: %.3f m, %d waypoints"
                % (self.report["plan"]["path_length_m"], len(self.plan.path))
            )
            self._set_phase("following_path")
            return

        if self.phase == "following_path":
            self._follow_path(now)
            return

        if self.phase == "aligning":
            self._align(now)
            return

        if self.phase == "settling":
            self._command()
            if now - self.phase_started >= self.settle_time_s:
                self._finish(None)

    def _follow_path(self, now):
        x, y, heading = self._pose()
        distance_to_goal = math.hypot(
            self.candidate.x - x, self.candidate.y - y
        )
        if distance_to_goal <= self.align_position_switch:
            self._command()
            self._set_phase("aligning")
            return

        nearest = min(
            range(len(self.plan.path)),
            key=lambda index: math.hypot(
                self.plan.path[index][0] - x,
                self.plan.path[index][1] - y,
            ),
        )
        target = self.plan.path[-1]
        for point in self.plan.path[nearest + 1:]:
            if math.hypot(point[0] - x, point[1] - y) >= 0.55:
                target = point
                break
        desired_heading = math.atan2(target[1] - y, target[0] - x)
        error = wrap(desired_heading - heading)
        angular = max(-0.25, min(0.25, 0.75 * error))
        if abs(error) > 0.15:
            linear = 0.0
        else:
            linear = min(0.18, 0.50 * distance_to_goal)
            linear *= math.cos(error)
        self._command(linear, angular)
        if now - self.last_debug >= 2.0:
            self.get_logger().info(
                "follow pose=(%.3f, %.3f, %.3f) error=%.3f "
                "target=(%.3f, %.3f) cmd=(%.3f, %.3f)"
                % (
                    x,
                    y,
                    heading,
                    error,
                    target[0],
                    target[1],
                    linear,
                    angular,
                )
            )
            self.last_debug = now

    def _align(self, now):
        _, _, heading = self._pose()
        error = wrap(self.candidate.yaw - heading)
        if abs(error) <= self.align_yaw_tolerance:
            self._command()
            self._set_phase("settling")
            return
        angular = max(-0.20, min(0.20, 0.65 * error))
        self._command(0.0, angular)

    def _finish(self, failure):
        if self.phase in ("complete", "failed"):
            return
        self.phase = "failed" if failure else "complete"
        self._command()
        x, y, heading = self._pose() if self.odom is not None else (None, None, None)
        position_error = (
            math.hypot(x - self.candidate.x, y - self.candidate.y)
            if x is not None
            else None
        )
        yaw_error = (
            abs(wrap(heading - self.candidate.yaw))
            if heading is not None
            else None
        )
        twist = self.odom.twist.twist if self.odom is not None else None
        linear_speed = (
            math.hypot(twist.linear.x, twist.linear.y) if twist else None
        )
        angular_speed = abs(twist.angular.z) if twist else None
        stopped = (
            linear_speed is not None
            and angular_speed is not None
            and linear_speed <= 0.02
            and angular_speed <= 0.04
        )
        self.report.update(
            {
                "phase": self.phase,
                "final_pose": None if x is None else {"x": x, "y": y, "yaw": heading},
                "position_error_m": position_error,
                "yaw_error_rad": yaw_error,
                "linear_speed_mps": linear_speed,
                "angular_speed_radps": angular_speed,
                "stopped": stopped,
                "task_accepted": bool(
                    failure is None
                    and position_error is not None
                    and yaw_error is not None
                    and position_error <= self.position_tolerance
                    and yaw_error <= self.yaw_tolerance
                    and stopped
                ),
                "uses_nmpc": False,
                "limitation": (
                    "Humble Gazebo Classic adapter; local A* and pure-pursuit "
                    "replace unavailable Humble Nav2 binaries."
                ),
            }
        )
        if failure:
            self.report["error"] = failure
        report_file = self.run_dir / "report.json"
        report_file.write_text(json.dumps(self.report, indent=2), encoding="utf-8")
        print("SAVED: %s" % report_file, flush=True)
        print(
            "RESULT: %s"
            % json.dumps(
                {
                    key: self.report[key]
                    for key in (
                        "error",
                        "task_accepted",
                        "position_error_m",
                        "yaw_error_rad",
                        "stopped",
                    )
                    if key in self.report
                }
            ),
            flush=True,
        )
        if failure:
            self.get_logger().error(failure)
        else:
            self.get_logger().info("Classic perimeter task completed")


def main(args=None):
    rclpy.init(args=args)
    node = PerimeterClassicTask()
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
