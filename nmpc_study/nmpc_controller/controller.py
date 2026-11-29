# -*- coding: utf-8 -*-
"""NmpcController：滚动时域闭环控制器（08 §8.2 流程的工程封装）。

每个控制周期（step）：
    1. 以状态估计、目标、上一周期实际指令求解 NMPC（带时域平移 warm start）；
    2. 只提取 U(0)；
    3. 求解失败时兜底：保持上一周期指令（08 §8.3）。

使用示例：

    params = load_temporary()                       # ⚠️ 临时参数，非实测
    ctrl = NmpcController(params)
    ctrl.set_target(TargetPose(0.6, 0.0, 0.0))
    while running:
        state = estimator.state                     # 状态估计（真实 AGV 用定位/里程计）
        cmd = ctrl.step(state)                      # 只执行 U(0)
        actuator.send(cmd)                          # 仿真 / ROS2 / STM32
"""

import numpy as np

from nmpc_controller.interfaces import ActuatorCmd, RobotState, TargetPose
from nmpc_controller.nmpc import OK_STATUS, NmpcProblem


class NmpcController:
    """闭环 NMPC 控制器。构建一次 NmpcProblem，循环调用 step()。"""

    def __init__(self, params):
        """
        Args:
            params: Params（机械参数/约束/权重/时域/求解器选项全部由此传入）
        """
        self.params = params
        self._prob = NmpcProblem(
            params.N,
            params.weights_dict(),
            params.limits_dict(),
            params.Ts,
            ipopt_opts=params.ipopt_opts,
        )
        self._target = TargetPose(0.0, 0.0, 0.0)
        self._path_start = None
        self._last_cross_track = None
        self._w_prev = None            # 上一周期最优序列（warm start 用）
        self._u_prev = np.zeros(3)     # 上一周期实际执行指令
        self.last = None               # 最近一次求解结果（status/iter/f/...）

    def set_target(self, target: TargetPose):
        self._target = target
        self._path_start = None
        self._last_cross_track = None

    def reset(self):
        """Reset episode-dependent controller state without rebuilding IPOPT."""
        self._w_prev = None
        self._u_prev = np.zeros(3)
        self._path_start = None
        self._last_cross_track = None
        self.last = None

    def step(self, state: RobotState) -> ActuatorCmd:
        """执行一个控制周期。

        Args:
            state: 当前状态估计（RobotState）

        Returns:
            ActuatorCmd：本周期应下发给底层的指令 U(0)
        """
        if self._path_start is None:
            self._path_start = np.array([state.x, state.y])
        w0 = None
        if self._w_prev is not None:
            w0 = np.concatenate([self._w_prev[3:], np.zeros(3)])   # 时域平移 warm start

        res = self._prob.solve(
            state.to_array(),
            self._target.to_array(),
            self._u_prev,
            self.params.mechanical(),
            self.params.Ts,
            w0=w0,
            path_start=self._path_start,
        )
        self.last = res

        if res["status"] in OK_STATUS:
            command = res["w"][0:3].copy()
            if self.params.steering_stabilizer:
                wheel_speed = 0.5 * (command[0] + command[1])
                command[0] = wheel_speed
                command[1] = wheel_speed
                command[2] = self._stabilized_steering_rate(state)
            if self.params.steering_center_lock:
                command[2] = float(
                    np.clip(-4.0 * state.delta, -self.params.u_delta_max,
                            self.params.u_delta_max)
                )
            command = self._apply_terminal_maneuver(state, command)
            cmd = ActuatorCmd.from_array(command)
            self._w_prev = res["w"]
        else:
            cmd = ActuatorCmd.from_array(self._u_prev)             # 兜底：保持上周期指令
            self._w_prev = None

        self._u_prev = cmd.to_array()
        return cmd

    def _apply_terminal_maneuver(self, state, command):
        """Use a low-speed pose controller with the steering centered."""
        dx = self._target.x - state.x
        dy = self._target.y - state.y
        if np.hypot(dx, dy) > self.params.terminal_position_switch:
            return command

        cos_theta = np.cos(state.theta)
        sin_theta = np.sin(state.theta)
        forward_error = cos_theta * dx + sin_theta * dy
        lateral_error = -sin_theta * dx + cos_theta * dy
        heading_error = np.arctan2(
            np.sin(self._target.theta - state.theta),
            np.cos(self._target.theta - state.theta),
        )
        turn_rate = np.clip(
            self.params.terminal_turn_gain * heading_error
            + self.params.terminal_lateral_gain * lateral_error,
            -self.params.terminal_turn_rate_max,
            self.params.terminal_turn_rate_max,
        )
        linear_speed = np.clip(
            self.params.terminal_linear_gain * forward_error,
            -self.params.terminal_linear_speed_max,
            self.params.terminal_linear_speed_max,
        )
        linear_speed *= max(0.0, float(np.cos(heading_error)))
        wheel_mean = linear_speed / self.params.r
        wheel_difference = turn_rate * self.params.b / self.params.r
        steering_rate = (
            -2.0 * state.delta
            if self.params.steering_center_lock
            else command[2]
        )
        return np.array([
            wheel_mean - 0.5 * wheel_difference,
            wheel_mean + 0.5 * wheel_difference,
            steering_rate,
        ])

    def _stabilized_steering_rate(self, state):
        """Track the fixed straight path with a damped steering-angle loop."""
        tx, ty, _ = self._target.to_array()
        sx, sy = self._path_start
        path_dx = tx - sx
        path_dy = ty - sy
        path_norm = np.hypot(path_dx, path_dy)
        if path_norm < 0.1 or np.hypot(tx - state.x, ty - state.y) < 0.05:
            self._last_cross_track = None
            return 0.0

        ux = path_dx / path_norm
        uy = path_dy / path_norm
        cross_track = ux * (state.y - sy) - uy * (state.x - sx)
        direction = np.arctan2(path_dy, path_dx)
        if abs(cross_track) < self.params.steering_deadband:
            correction = 0.0
        else:
            if self._last_cross_track is None:
                cross_rate = 0.0
            else:
                cross_rate = np.clip(
                    (cross_track - self._last_cross_track) / self.params.Ts,
                    -0.25,
                    0.25,
                )
            correction = (
                -self.params.steering_cross_gain * cross_track
                - self.params.steering_cross_rate_gain * cross_rate
            )
        self._last_cross_track = cross_track
        correction = np.clip(
            correction,
            -self.params.steering_correction_limit,
            self.params.steering_correction_limit,
        )
        desired_steering = np.arctan2(
            np.sin(direction + correction - state.theta),
            np.cos(direction + correction - state.theta),
        )
        rate = self.params.steering_rate_gain * (
            desired_steering - state.delta
        )
        return float(
            np.clip(
                rate,
                -self.params.u_delta_max,
                self.params.u_delta_max,
            )
        )
