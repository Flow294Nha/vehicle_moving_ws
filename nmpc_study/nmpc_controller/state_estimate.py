# -*- coding: utf-8 -*-
"""状态估计接口（阶段 5）。

- StateEstimator：抽象接口。
- GroundTruthStateEstimator：仿真专用，用模型直接推进"真值"（假设模型即真车）。

⚠️ 真实 AGV 的状态估计（里程计/IMU/定位融合，如 EKF）必须基于实测数据标定验证，
   未实测前不得宣称可用（开发原则 #2）。真实估计器实现时保持本接口不变。
"""

import abc

from nmpc_controller.interfaces import ActuatorCmd, RobotState
from nmpc_controller.kinematics import f_step_np


class StateEstimator(abc.ABC):
    """状态估计接口：每个控制周期向控制器提供当前位姿 X = [x, y, θ, δ]ᵀ。"""

    @abc.abstractmethod
    def state(self) -> RobotState:
        """返回当前状态估计。"""


class GroundTruthStateEstimator(StateEstimator):
    """仿真专用真值推进器（模型即真车，见 sim/closed_loop.py 说明）。"""

    def __init__(self, initial: RobotState):
        self._X = initial.to_array().copy()

    @property
    def state(self) -> RobotState:
        return RobotState.from_array(self._X)

    def update(self, cmd: ActuatorCmd, params):
        """用预测模型前进一步（params: Params，取 mechanical() 与 Ts）。"""
        self._X = f_step_np(self._X, cmd.to_array(), params.mechanical(), params.Ts)
