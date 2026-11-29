# -*- coding: utf-8 -*-
"""阶段 4 共享数据：闭环仿真场景表与问题构建（tests/test_closed_loop.py 与 sim/animate.py 共用）

场景定义对应 09_开发任务五阶段.md 阶段 4：
    直线运动 / 原地转向（万向轮支撑已确认可行，11.1 A6/A9）/ 斜向移动 / 带方向约束到达

集中放在这里，避免测试脚本与可视化脚本各存一份、日后漂移不一致（开发原则 #3）。
"""

import math

import numpy as np

import params_temporary as tp
from nmpc import NmpcProblem

# 机械参数向量 P = [r, b, a]（临时值，见 config/params_temporary.py）
P = np.array([tp.R_WHEEL, tp.B_TRACK, tp.A_OFFSET])

# 代价权重（临时值）
WEIGHTS = {
    "q_p": tp.Q_P, "q_theta": tp.Q_THETA, "q_delta": tp.Q_DELTA,
    "q_cross": tp.Q_CROSS,
    "r_L": tp.R_WL, "r_R": tp.R_WR, "r_delta": tp.R_UD,
    "S": tp.S_DIAG, "Qf": tp.QF_DIAG,
}

# 执行器约束（临时值）
LIMITS = {
    "w_max": tp.W_MAX, "u_delta_max": tp.U_DELTA_MAX,
    "delta_max": tp.DELTA_MAX, "alpha_max": tp.ALPHA_MAX,
    "delta_alpha_max": tp.DELTA_ALPHA_MAX,
}

# (名称, X0, target, 最大步数, 位置误差阈值, 朝向误差阈值)
SCENARIOS = [
    ("直线运动",         [0.0, 0.0, 0.0, 0.0], [0.8, 0.0, 0.0],         250, 0.03, 0.10),
    ("原地转向",         [0.0, 0.0, 0.0, 0.0], [0.0, 0.0, math.pi / 2], 350, 0.06, 0.05),
    ("斜向移动",         [0.0, 0.0, 0.0, 0.0], [0.6, 0.5, 0.0],         300, 0.04, 0.10),
    ("带方向约束到达",   [0.0, 0.0, 0.0, 0.0], [0.6, -0.4, -math.pi / 2], 300, 0.04, 0.10),
]


def make_problem():
    """按 config/params_temporary.py 构建 NmpcProblem 实例。"""
    return NmpcProblem(tp.N_HORIZON, WEIGHTS, LIMITS, tp.TS, ipopt_opts=tp.IPOPT_OPTS)
