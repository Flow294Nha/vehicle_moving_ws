#!/usr/bin/env python3
"""Send the configured perimeter vehicle pose through the RunMission contract."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import uuid

from action_msgs.msg import GoalStatus
from agv_interfaces.action import RunMission
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission-id")
    parser.add_argument("--vehicle-x", type=float)
    parser.add_argument("--vehicle-y", type=float)
    parser.add_argument("--vehicle-yaw", type=float)
    parser.add_argument("--server-timeout", type=float, default=10.0)
    parser.add_argument("--result-timeout", type=float, default=300.0)
    parser.add_argument("--use-sim-time", action="store_true")
    return parser.parse_args()


def make_vehicle_pose(profile, args, stamp):
    vehicle = profile["vehicle"]
    pose = PoseStamped()
    pose.header.stamp = stamp
    pose.header.frame_id = profile.get("frame", "map")
    pose.pose.position.x = (
        vehicle["x"] if args.vehicle_x is None else args.vehicle_x
    )
    pose.pose.position.y = (
        vehicle["y"] if args.vehicle_y is None else args.vehicle_y
    )
    yaw = vehicle["yaw"] if args.vehicle_yaw is None else args.vehicle_yaw
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    args = parse_args()
    profile = json.loads(
        (
            Path(get_package_share_directory("agv_perimeter_nav"))
            / "config"
            / "profile.json"
        ).read_text()
    )
    mission_id = args.mission_id or (
        "perimeter-"
        + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + "-"
        + uuid.uuid4().hex[:8]
    )

    rclpy.init()
    node = Node("perimeter_mission_client")
    if args.use_sim_time:
        node.set_parameters([Parameter("use_sim_time", value=True)])
    client = ActionClient(node, RunMission, "/run_mission")
    try:
        if not client.wait_for_server(timeout_sec=args.server_timeout):
            raise RuntimeError("Mission Manager /run_mission server unavailable")

        goal = RunMission.Goal()
        goal.mission_id = mission_id
        goal.vehicle_pose = make_vehicle_pose(
            profile, args, node.get_clock().now().to_msg()
        )

        def feedback_callback(message):
            feedback = message.feedback
            print(
                "FEEDBACK: "
                + json.dumps(
                    {
                        "mission_id": mission_id,
                        "stage": int(feedback.stage),
                        "detail": feedback.detail,
                    },
                    ensure_ascii=False,
                ),
                flush=True,
            )

        send_future = client.send_goal_async(
            goal, feedback_callback=feedback_callback
        )
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
        if not send_future.done():
            raise RuntimeError("Timed out sending RunMission goal")
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError("Mission Manager rejected RunMission goal")

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            node, result_future, timeout_sec=args.result_timeout
        )
        if not result_future.done():
            handle.cancel_goal_async()
            raise RuntimeError("Timed out waiting for RunMission result")

        wrapped = result_future.result()
        result = wrapped.result
        accepted = (
            wrapped.status == GoalStatus.STATUS_SUCCEEDED
            and result.result_code == RunMission.Result.RESULT_SUCCEEDED
        )
        print(
            "RESULT: "
            + json.dumps(
                {
                    "mission_id": mission_id,
                    "status": int(wrapped.status),
                    "result_code": int(result.result_code),
                    "message": result.message,
                    "task_accepted": accepted,
                },
                ensure_ascii=False,
            ),
            flush=True,
        )
        if not accepted:
            raise RuntimeError(result.message or "RunMission failed")
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
