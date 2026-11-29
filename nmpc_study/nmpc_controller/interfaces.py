# -*- coding: utf-8 -*-
"""接口数据类型与执行器接口抽象（阶段 5）。

- 数据类型：RobotState / TargetPose / ActuatorCmd（frozen dataclass，与 np.array 互转）
- 执行器接口：ActuatorInterface（Protocol）
    - SimActuator   仿真：记录指令历史
    - Ros2Actuator  ROS 2 预留（未实现，设计见 12_工程化接口设计.md）
    - SerialActuator STM32 串口预留（未实现，帧格式草案见 12_工程化接口设计.md）
"""

from dataclasses import dataclass
from typing import Protocol

import numpy as np


@dataclass(frozen=True)
class RobotState:
    """AGV 底盘几何中心位姿（世界系），对应 X = [x, y, θ, δ]ᵀ。"""

    x: float
    y: float
    theta: float      # 底盘朝向 [rad]
    delta: float      # 差速轮组转向角 [rad]

    def to_array(self):
        return np.array([self.x, self.y, self.theta, self.delta])

    @classmethod
    def from_array(cls, arr):
        return cls(float(arr[0]), float(arr[1]), float(arr[2]), float(arr[3]))


@dataclass(frozen=True)
class TargetPose:
    """目标位姿 [xt, yt, θt]ᵀ（θt 为期望底盘朝向）。"""

    x: float
    y: float
    theta: float

    def to_array(self):
        return np.array([self.x, self.y, self.theta])

    @classmethod
    def from_array(cls, arr):
        return cls(float(arr[0]), float(arr[1]), float(arr[2]))


@dataclass(frozen=True)
class ActuatorCmd:
    """执行器指令 U = [ωL, ωR, uδ]ᵀ。

    语义：底层（STM32）转速目标值；电机电流/速度闭环由底层完成。
    """

    w_L: float        # 左轮角速度 [rad/s]
    w_R: float        # 右轮角速度 [rad/s]
    u_delta: float    # 舵机角速度 [rad/s]

    def to_array(self):
        return np.array([self.w_L, self.w_R, self.u_delta])

    @classmethod
    def from_array(cls, arr):
        return cls(float(arr[0]), float(arr[1]), float(arr[2]))


class ActuatorInterface(Protocol):
    """执行器接口：控制周期内把 ActuatorCmd 下发给底层。"""

    def send(self, cmd: ActuatorCmd) -> None: ...


class SimActuator:
    """仿真执行器：只记录指令历史，不做真实硬件动作。"""

    def __init__(self):
        self.history = []

    def send(self, cmd: ActuatorCmd) -> None:
        self.history.append(cmd)


class Ros2Actuator:
    """ROS 2 接口预留（未实现）。

    规划（详见 12_工程化接口设计.md §ROS 2 接口预留）：
        - 发布 ActuatorCmd 到 /cmd_wheel 话题（需新增自定义 msg，参考 ros2_ws/src/robot_msgs）；
        - 订阅状态话题 /robot_state，状态融合在 StateEstimator 实现中完成；
        - Params 由 ROS 2 参数服务器加载并覆盖默认值。
    本类在接入 rclpy 之前不提供可用实现，避免把"预留"误当"可用"。
    """

    def __init__(self, *args, **kwargs):
        raise NotImplementedError(
            "Ros2Actuator 是预留接口（设计见 12_工程化接口设计.md），"
            "需在 ROS 2 环境中接入 rclpy 后实现。"
        )


class SerialActuator:
    """STM32 串口接口预留（未实现）。

    规划（详见 12_工程化接口设计.md §STM32 通信接口预留）：
        - 物理层：UART 或 CAN（待与固件确定）；
        - 帧格式草案：0xAA 0x55 | len | type | wL | wR | uδ | CRC16；
        - 发送频率 = 1/Ts，带超时、断连检测与复位策略。
    帧格式必须与固件（firmware/）联调确定，当前仅为草案。
    """

    def __init__(self, *args, **kwargs):
        raise NotImplementedError(
            "SerialActuator 是预留接口（设计见 12_工程化接口设计.md），"
            "帧格式需与 STM32 固件联调确定后实现。"
        )
