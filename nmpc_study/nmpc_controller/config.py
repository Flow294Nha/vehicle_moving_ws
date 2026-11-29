# -*- coding: utf-8 -*-
"""参数集中管理（开发原则 #3）：机械参数、执行器约束、权重、时域、求解器选项。

真实参数替换流程：
    1. 实测/设计数据到位后，更新 `config/params_temporary.py`（或新建 params_measured.py）；
    2. 每个数值注明来源与单位；
    3. 未实测前，任何面向真车的结论都不成立（开发原则 #2）。
"""

from dataclasses import dataclass, field, replace

import numpy as np


@dataclass(frozen=True)
class Params:
    """NMPC 全部可配置参数的不可变容器。

    注意：本容器默认值对应 config/params_temporary.py 的临时值，
    真实参数必须由实测/设计数据替换。
    """

    # ---- 机械参数 ----
    r: float              # 驱动轮半径 [m]
    b: float              # 左右驱动轮中心距离 [m]
    a: float              # 转向中心相对几何中心纵向偏置 [m]（已确认在几何中心前方）
    # ---- 控制 ----
    Ts: float             # 控制采样周期 [s]
    N: int                # 预测时域长度
    # ---- 执行器约束 ----
    w_max: float          # 电机最大转速 [rad/s]
    u_delta_max: float    # 舵机最大角速度 [rad/s]
    delta_max: float      # 舵机最大转角 [rad]；inf 表示无机械角度上限
    alpha_max: float      # 电机最大角加速度 [rad/s²]
    delta_alpha_max: float  # 舵机最大角加速度 [rad/s²]
    # ---- 代价权重（06_代价函数.md）----
    q_p: float            # 位置误差权重
    q_theta: float        # 方向误差权重
    q_delta: float        # 舵机角度回中权重
    q_cross: float        # 相对起点-目标连线的横向偏差权重
    r_L: float            # 左轮控制量权重
    r_R: float            # 右轮控制量权重
    r_delta: float        # 舵机角速度控制量权重
    S: tuple = (0.01, 0.01, 0.005)        # 控制变化率权重（对角）
    Qf: tuple = (200.0, 200.0, 80.0)      # 终端权重（对角 [x, y, θ]）
    steering_stabilizer: bool = False
    steering_center_lock: bool = False
    steering_cross_gain: float = 0.5
    steering_cross_rate_gain: float = 1.0
    steering_rate_gain: float = 1.0
    steering_correction_limit: float = 0.08
    steering_deadband: float = 0.02
    terminal_position_switch: float = 0.10
    terminal_turn_gain: float = 1.5
    terminal_turn_rate_max: float = 0.5
    terminal_linear_gain: float = 1.5
    terminal_linear_speed_max: float = 0.04
    terminal_lateral_gain: float = 1.5
    # ---- 求解器 ----
    ipopt_opts: dict = field(default_factory=dict)

    def mechanical(self):
        """机械参数向量 P = [r, b, a]ᵀ。"""
        return np.array([self.r, self.b, self.a])

    def limits_dict(self):
        """执行器约束字典（07_执行器约束.md 的参数集）。"""
        return {
            "w_max": self.w_max,
            "u_delta_max": self.u_delta_max,
            "delta_max": self.delta_max,
            "alpha_max": self.alpha_max,
            "delta_alpha_max": self.delta_alpha_max,
        }

    def weights_dict(self):
        """代价权重字典（06_代价函数.md 的参数集）。"""
        return {
            "q_p": self.q_p,
            "q_theta": self.q_theta,
            "q_delta": self.q_delta,
            "q_cross": self.q_cross,
            "r_L": self.r_L,
            "r_R": self.r_R,
            "r_delta": self.r_delta,
            "S": self.S,
            "Qf": self.Qf,
        }


def load_temporary():
    """从 config/params_temporary.py 加载参数（⚠️ 全部为明确标注的临时值）。"""
    from config import params_temporary as tp

    return Params(
        r=tp.R_WHEEL, b=tp.B_TRACK, a=tp.A_OFFSET,
        Ts=tp.TS, N=tp.N_HORIZON,
        w_max=tp.W_MAX, u_delta_max=tp.U_DELTA_MAX,
        delta_max=tp.DELTA_MAX, alpha_max=tp.ALPHA_MAX,
        delta_alpha_max=tp.DELTA_ALPHA_MAX,
        q_p=tp.Q_P, q_theta=tp.Q_THETA, q_delta=tp.Q_DELTA,
        q_cross=tp.Q_CROSS,
        r_L=tp.R_WL, r_R=tp.R_WR, r_delta=tp.R_UD,
        S=tp.S_DIAG, Qf=tp.QF_DIAG,
        ipopt_opts=dict(tp.IPOPT_OPTS),
    )


def load_physics():
    """Load the straight-line contact-physics stabilization profile."""
    return replace(
        load_temporary(),
        q_delta=0.0,
        q_cross=300.0,
        u_delta_max=1.0,
        delta_alpha_max=4.0,
        # The physical vehicle uses both differential wheel yaw and steering.
        # Forcing equal wheel speeds here removes the NMPC yaw-correction channel
        # and turns small model errors into sustained steering oscillation.
        steering_stabilizer=False,
        # Keep the steering channel available for oblique and lateral motion.
        steering_center_lock=False,
        terminal_position_switch=0.10,
        terminal_turn_gain=1.5,
        terminal_turn_rate_max=0.5,
        terminal_linear_gain=1.5,
        terminal_linear_speed_max=0.04,
        terminal_lateral_gain=1.5,
    )
