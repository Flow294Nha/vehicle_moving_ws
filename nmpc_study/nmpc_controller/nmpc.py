# -*- coding: utf-8 -*-
"""NMPC 优化问题构建与求解（阶段 3 实现，阶段 5 迁移至 nmpc_controller 包）。

数学依据：
    nmpc_study/05_优化变量.md           优化变量 w = [U(0); ...; U(N-1)] ∈ R^{3N}
    nmpc_study/06_代价函数.md           五项代价与求和范围约定（§6.6）
    nmpc_study/07_执行器约束.md         盒式约束 + 跨时刻耦合约束
    nmpc_study/08_优化求解与控制流程.md  滚动时域控制

优化问题：

    min  J(w)
    s.t. 离散运动学模型约束（前向欧拉递推，单次射击在内部消去，见 04）
         电机转速    −ωmax  ≤ ωL(k), ωR(k) ≤ ωmax        （盒式 lbw/ubw）
         舵机角速度  −uδmax ≤ uδ(k)     ≤ uδmax          （盒式 lbw/ubw）
         舵机角度    −δmax  ≤ δ(k)      ≤ δmax, k=1..N   （g 约束）
         电机加速度  |Δω(k)| ≤ αmax·Ts, k=0..N−1          （g 约束，Δω(0)=ω(0)−ω_prev）
         舵机角加速度 |Δuδ(k)| ≤ δαmax·Ts, k=0..N−1       （g 约束）

代价函数（求和范围约定见 06 §6.6：阶段误差取 k=1..N−1，终端单独计，避免重复）：

    J_pos    = Σ_{k=1..N−1}  q_p · [(x−xt)² + (y−yt)²]
    J_ori    = Σ_{k=1..N−1}  q_θ · wrap(θ−θt)²
    J_delta  = Σ_{k=1..N−1}  q_δ · δ(k)²
    J_cross  = Σ_{k=1..N}    q_cross · e_cross(k)²
    J_ctrl   = Σ_{k=0..N−1}  [r_L·ωL² + r_R·ωR² + r_δ·uδ²]
    J_smooth = Σ_{k=0..N−1}  ΔU(k)ᵀ·S·ΔU(k)，ΔU(0)=U(0)−U_prev，ΔU(k)=U(k)−U(k−1)
    J_term   = e(N)ᵀ·Qf·e(N)，e = [x−xt, y−yt, wrap(θ−θt)]ᵀ

角度 wrap 采用 atan2(sin, cos) 实现（可微；备选方案见 06 §6.2 / 11.4）。

说明：
    - 舵机角加速度约束已加入；第一拍使用上一周期实际 uδ 作为差分起点。
    - 滚动时域闭环由 nmpc_controller/controller.py（NmpcController）实现。
"""

import casadi as ca
import numpy as np

from nmpc_controller.kinematics import build_f_step

OK_STATUS = ("Solve_Succeeded", "Solved_To_Acceptable_Level")


def wrap_err(d):
    """角度误差映射到 (−π, π]，可微实现（06 §6.2）。"""
    return ca.atan2(ca.sin(d), ca.cos(d))


class NmpcProblem:
    """NMPC 优化问题（符号定义 + IPOPT 求解器）。

    参数向量 p（16 维）布局：
        p[0:4]   X0     当前状态 [x, y, θ, δ]
        p[4:7]   target 目标 [xt, yt, θt]
        p[7:9]   path_start 回合起始位置 [x0, y0]
        p[9:12]  U_prev 上一控制周期实际执行的控制量 [ωL, ωR, uδ]
        p[12:15] P      机械参数 [r, b, a]
        p[15]    Ts     采样周期
    """

    def __init__(self, N, weights, limits, Ts, ipopt_opts=None):
        assert N >= 1
        w_max = limits["w_max"]
        u_delta_max = limits["u_delta_max"]
        delta_max = limits["delta_max"]
        alpha_max = limits["alpha_max"]
        delta_alpha_max = limits["delta_alpha_max"]

        f_step = build_f_step()

        # ---- 优化变量与参数 ----
        w = ca.MX.sym("w", 3 * N)
        p = ca.MX.sym("p", 16)
        X0 = p[0:4]
        target = p[4:7]
        path_start = p[7:9]
        U_prev = p[9:12]
        Pm = p[12:15]
        Ts_sym = p[15]

        Us = [w[3 * k:3 * k + 3] for k in range(N)]

        # ---- 递推 + 代价 + 约束 ----
        J = 0.0
        g_terms = []
        Xk = X0
        path_dx = target[0] - path_start[0]
        path_dy = target[1] - path_start[1]
        path_norm2 = path_dx ** 2 + path_dy ** 2
        path_norm = ca.sqrt(path_norm2 + 1.0e-6)
        path_gate = path_norm2 / (path_norm2 + 1.0e-4)
        for k in range(N):
            Uk = Us[k]
            Xk = f_step(Xk, Uk, Pm, Ts_sym)          # 模型约束在递推中消去

            U_last = U_prev if k == 0 else Us[k - 1]

            # 控制量代价（06 §6.3）
            J += weights["r_L"] * Uk[0] ** 2 \
               + weights["r_R"] * Uk[1] ** 2 \
               + weights["r_delta"] * Uk[2] ** 2

            # 控制变化率代价（06 §6.4）
            dU = Uk - U_last
            sL, sR, sD = weights["S"]
            J += sL * dU[0] ** 2 + sR * dU[1] ** 2 + sD * dU[2] ** 2

            # 阶段位置/方向代价（k = 1..N−1；终端单独计，避免重复，06 §6.6）
            if k < N - 1:
                J += weights["q_p"] * ((Xk[0] - target[0]) ** 2 + (Xk[1] - target[1]) ** 2)
                J += weights["q_theta"] * wrap_err(Xk[2] - target[2]) ** 2
                J += weights["q_delta"] * Xk[3] ** 2
                cross_track = (
                    -path_dy * (Xk[0] - path_start[0])
                    + path_dx * (Xk[1] - path_start[1])
                ) / path_norm
                J += weights["q_cross"] * path_gate * cross_track ** 2

            # 舵机角度约束（07 §7.2，状态约束 → g）
            g_terms.append(Xk[3])
            # 电机加速度约束（07 §7.4，跨时刻耦合 → g）
            g_terms.append(Uk[0] - U_last[0])
            g_terms.append(Uk[1] - U_last[1])
            g_terms.append(Uk[2] - U_last[2])

        # ---- 终端误差（06 §6.5）----
        eN = ca.vertcat(Xk[0] - target[0],
                        Xk[1] - target[1],
                        wrap_err(Xk[2] - target[2]))
        qf = ca.DM(weights["Qf"])
        J += eN.T @ ca.diag(qf) @ eN
        # The steering angle is not represented in eN. Without a terminal
        # centering term the optimizer can finish the horizon with a nonzero
        # steering angle and use the preceding u_delta samples to swing back.
        J += weights["q_delta"] * Xk[3] ** 2
        cross_track_N = (
            -path_dy * (Xk[0] - path_start[0])
            + path_dx * (Xk[1] - path_start[1])
        ) / path_norm
        J += weights["q_cross"] * path_gate * cross_track_N ** 2

        # ---- 边界 ----
        lbw = ca.repmat(ca.vertcat(-w_max, -w_max, -u_delta_max), N, 1)
        ubw = ca.repmat(ca.vertcat(w_max, w_max, u_delta_max), N, 1)
        g = ca.vertcat(*g_terms)                                   # 4N 维
        lbg = ca.repmat(
            ca.vertcat(
                -delta_max,
                -alpha_max * Ts,
                -alpha_max * Ts,
                -delta_alpha_max * Ts,
            ),
            N,
            1,
        )
        ubg = ca.repmat(
            ca.vertcat(
                delta_max,
                alpha_max * Ts,
                alpha_max * Ts,
                delta_alpha_max * Ts,
            ),
            N,
            1,
        )

        # ---- IPOPT（CasADi 3.8 要求插件选项带 ipopt. 前缀）----
        opts = dict(ipopt_opts or {})
        opts.setdefault("ipopt.print_level", 0)
        opts.setdefault("ipopt.max_iter", 200)
        opts.setdefault("ipopt.tol", 1e-8)
        opts.setdefault("print_time", 0)
        prob = {"x": w, "f": J, "g": g, "p": p}
        self.solver = ca.nlpsol("ipopt_solver", "ipopt", prob, opts)

        # ---- 辅助函数 ----
        self.N = N
        self.w = w
        self.p = p
        self.lbw, self.ubw = lbw, ubw
        self.lbg, self.ubg = lbg, ubg
        self.g_fun = ca.Function("g", [p, w], [g])

        def rollout(p_, w_):
            """由 (p, w) 计算完整状态轨迹 X(0..N)，4(N+1) 拼接。"""
            Xs = [p_[0:4]]
            Xk_ = p_[0:4]
            for k in range(N):
                Xk_ = f_step(
                    Xk_,
                    w_[3 * k:3 * k + 3],
                    p_[12:15],
                    p_[15],
                )
                Xs.append(Xk_)
            return ca.vertcat(*Xs)

        self.X_traj = ca.Function("X_traj", [p, w], [rollout(p, w)])

    def solve(self, X0, target, U_prev, params, Ts, w0=None, path_start=None):
        """单次求解。

        Args:
            X0, target, U_prev: np.array（长度 4 / 3 / 3）
            params: np.array([r, b, a])
            Ts: float
            w0: 初始猜测（默认全 0；可传入上一周期解做 warm start）
            path_start: 固定直线参考路径起点；默认使用当前 X0 的 xy
        """
        if path_start is None:
            path_start = np.asarray(X0, float)[0:2]
        p_val = np.concatenate([np.asarray(X0, float),
                                np.asarray(target, float),
                                np.asarray(path_start, float),
                                np.asarray(U_prev, float),
                                np.asarray(params, float),
                                [float(Ts)]])
        if w0 is None:
            w0 = np.zeros(3 * self.N)
        sol = self.solver(x0=w0, p=p_val,
                          lbx=self.lbw, ubx=self.ubw,
                          lbg=self.lbg, ubg=self.ubg)
        w_opt = np.array(sol["x"]).ravel()
        X_traj = np.array(self.X_traj(p_val, w_opt)).ravel()
        g_val = np.array(self.g_fun(p_val, w_opt)).ravel()
        stats = self.solver.stats()
        return {
            "status": stats["return_status"],
            "iter": stats.get("iter_count", -1),
            "t_wall": stats.get("t_wall_total", -1.0),
            "f": float(sol["f"]),
            "w": w_opt,
            "X": X_traj,
            "g": g_val,
        }
