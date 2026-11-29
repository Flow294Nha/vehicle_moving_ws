# -*- coding: utf-8 -*-
"""运动学模型 v1.2（阶段 2 实现，阶段 5 迁移至 nmpc_controller 包）。

数学依据：
    nmpc_study/03_第一版运动学模型.md  §3.8（修正模型 v1.1）
    nmpc_study/03_第一版运动学模型.md  §3.10（舵机语义修正，2026-11-17）
    nmpc_study/04_离散时间预测模型.md  §4.2（前向欧拉离散）

连续模型（v1.2）：

    ẋ  = v·cos(θ+δ) + a·θ̇·sinθ
    ẏ  = v·sin(θ+δ) − a·θ̇·cosθ
    θ̇  = Ω                 # 差速轮产生的底盘偏航
    δ̇  = uδ

舵机语义：
    舵机只改变轮组相对底盘的朝向 δ，不直接改变底盘朝向 θ。
    左右轮差速产生 Ω，并驱动底盘偏航；两条通道因此解耦。
    仅打舵且左右轮指令为零时，θ̇ = Ω = 0，而 δ̇ = uδ。

中间量（见 04 §4.2）：
    v   = r·(ωR+ωL)/2      # 差速轮组沿自身朝向(θ+δ)的线速度
    Ω   = r·(ωR−ωL)/b      # 差速轮产生的底盘偏航角速度

符号约定：
    X = [x, y, θ, δ]ᵀ  状态（θ、δ 在预测模型中保持连续累加，不做 wrap）
    U = [ωL, ωR, uδ]ᵀ  控制
    P = [r, b, a]ᵀ     机械参数
"""

import casadi as ca


def build_f_cont():
    """建立连续模型 Ẋ = f_cont(X, U, P)。

    Returns:
        ca.Function: 输入 (X[4], U[3], P[3]) → 输出 X_dot[4]
    """
    # ---- 状态符号 ----
    x = ca.MX.sym("x")
    y = ca.MX.sym("y")
    theta = ca.MX.sym("theta")
    delta = ca.MX.sym("delta")
    X = ca.vertcat(x, y, theta, delta)

    # ---- 控制符号 ----
    wL = ca.MX.sym("wL")
    wR = ca.MX.sym("wR")
    u_delta = ca.MX.sym("u_delta")
    U = ca.vertcat(wL, wR, u_delta)

    # ---- 机械参数符号（外部参数，不写死）----
    r = ca.MX.sym("r")
    b = ca.MX.sym("b")
    a = ca.MX.sym("a")
    P = ca.vertcat(r, b, a)

    # ---- 中间量：对应 04 §4.2 的 v(k)、Ω(k)、θ̇(k) ----
    v = r * (wR + wL) / 2.0                # 轮组线速度
    Omega = r * (wR - wL) / b              # 差速轮产生的底盘偏航角速度
    theta_dot = Omega                       # 舵机不直接改变底盘朝向

    # ---- 连续运动学 v1.2（舵机与差速偏航解耦）----
    dx = v * ca.cos(theta + delta) + a * theta_dot * ca.sin(theta)
    dy = v * ca.sin(theta + delta) - a * theta_dot * ca.cos(theta)
    dtheta = theta_dot
    ddelta = u_delta

    X_dot = ca.vertcat(dx, dy, dtheta, ddelta)
    f_cont = ca.Function(
        "f_cont", [X, U, P], [X_dot],
        ["X", "U", "P"], ["X_dot"],
    )
    return f_cont


def build_f_step():
    """建立离散单步预测 X_next = f_step(X, U, P, Ts)（前向欧拉）。

    对应 04 §4.1：X(k+1) = X(k) + Ts · f(X(k), U(k), P)

    Returns:
        ca.Function: 输入 (X[4], U[3], P[3], Ts 标量) → 输出 X_next[4]
    """
    f_cont = build_f_cont()

    X = ca.MX.sym("X", 4)
    U = ca.MX.sym("U", 3)
    P = ca.MX.sym("P", 3)
    Ts = ca.MX.sym("Ts")                    # 标量

    X_next = X + Ts * f_cont(X, U, P)
    f_step = ca.Function(
        "f_step", [X, U, P, Ts], [X_next],
        ["X", "U", "P", "Ts"], ["X_next"],
    )
    return f_step


def f_step_np(X, U, P, Ts):
    """纯 NumPy 参考实现（与 CasADi 符号代码独立），供测试交叉对照。

    目的：防止符号代码抄写公式时出错（开发原则 #4）。
    """
    import numpy as np

    x, y, theta, delta = X
    wL, wR, u_delta = U
    r, b, a = P

    v = r * (wR + wL) / 2.0
    Omega = r * (wR - wL) / b
    theta_dot = Omega                    # 舵机不直接改变底盘朝向

    return np.array([
        x + Ts * (v * np.cos(theta + delta) + a * theta_dot * np.sin(theta)),
        y + Ts * (v * np.sin(theta + delta) - a * theta_dot * np.cos(theta)),
        theta + Ts * theta_dot,
        delta + Ts * u_delta,
    ])
