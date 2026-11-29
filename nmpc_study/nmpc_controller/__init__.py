# -*- coding: utf-8 -*-
"""nmpc_controller：无人移车 AGV NMPC 控制器包（阶段 5 工程化）

模块结构：
    config.py          Params 参数容器（机械参数/约束/权重/时域/求解器选项集中管理）
    kinematics.py      运动学模型 v1.2（f_cont / f_step / f_step_np）
    nmpc.py            NMPC 优化问题构建与求解（单次射击 + IPOPT）
    controller.py      NmpcController 闭环控制器（08 §8.2 流程封装）
    state_estimate.py  状态估计接口（仿真真值实现 + 真实估计器接口）
    interfaces.py      数据类型（RobotState/TargetPose/ActuatorCmd）与执行器接口
                       （仿真实现 + ROS2/STM32 预留）

⚠️ 所有机械参数目前都是"明确标注的临时值"（config/params_temporary.py），
   在没有实测数据验证前，不得宣称本算法适用于真实 AGV（开发原则 #2）。
"""

__version__ = "0.6.0"

from nmpc_controller.config import Params, load_physics, load_temporary
from nmpc_controller.controller import NmpcController
from nmpc_controller.interfaces import (
    ActuatorCmd,
    ActuatorInterface,
    RobotState,
    Ros2Actuator,
    SerialActuator,
    SimActuator,
    TargetPose,
)
from nmpc_controller.state_estimate import GroundTruthStateEstimator, StateEstimator

__all__ = [
    "Params",
    "load_temporary",
    "load_physics",
    "NmpcController",
    "RobotState",
    "TargetPose",
    "ActuatorCmd",
    "ActuatorInterface",
    "SimActuator",
    "Ros2Actuator",
    "SerialActuator",
    "StateEstimator",
    "GroundTruthStateEstimator",
]
