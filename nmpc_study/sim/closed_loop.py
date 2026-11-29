# -*- coding: utf-8 -*-
"""阶段 4：滚动时域闭环仿真（对应 08_优化求解与控制流程.md §8.2）

每个控制周期：
    1. 以当前状态 Xk、目标、上一周期实际执行指令 U_prev 求解 NMPC；
    2. 只提取第一个控制量 U(0)（Receding Horizon）；
    3. 用预测模型（NumPy 参考实现，与 CasADi 符号代码独立）前进一步；
    4. 求解失败时兜底：保持上一周期指令（08 §8.3 兜底策略），并记录状态。

warm start：把上一周期最优序列平移一位（丢掉 U(0)、末尾补零）作为本次初值，
可显著减少 IPOPT 迭代次数。

⚠️ 本阶段仿真假设"模型即真车"（理想闭环），用于验证控制器结构；
   真实 AGV 闭环还需状态估计、执行器动态与通信延迟（阶段 5 工程化再处理）。
"""

import time

import numpy as np

from kinematics import f_step_np

OK_STATUS = ("Solve_Succeeded", "Solved_To_Acceptable_Level")


def simulate(prob, X0, target, params, Ts, n_steps, warm_start=True):
    """滚动时域闭环仿真。

    Args:
        prob: NmpcProblem 实例
        X0, target: np.array（长度 4 / 3）
        params: np.array([r, b, a])
        Ts: 采样周期 [s]
        n_steps: 控制周期数（仿真时长 = n_steps × Ts）

    Returns:
        dict:
            t    (n_steps+1,) 时间轴
            X    (n_steps+1, 4) 状态轨迹（含初始状态）
            U    (n_steps, 3) 实际执行的控制序列
            info list[dict] 每步求解状态 {status, iter, t_wall}
    """
    N = prob.N
    X_hist = [np.asarray(X0, float).copy()]
    U_hist = []
    info = []
    U_prev = np.zeros(3)
    w_prev = None

    for _ in range(n_steps):
        Xk = X_hist[-1]

        w0 = None
        if warm_start and w_prev is not None:
            w0 = np.concatenate([w_prev[3:], np.zeros(3)])   # 时域平移 warm start

        t0 = time.perf_counter()
        res = prob.solve(Xk, target, U_prev, params, Ts, w0=w0)
        t_wall = time.perf_counter() - t0
        info.append({"status": res["status"], "iter": res["iter"], "t_wall": t_wall})

        if res["status"] in OK_STATUS:
            Uk = res["w"][0:3].copy()
            w_prev = res["w"]
        else:
            Uk = U_prev.copy()                               # 兜底：保持上一周期指令
            w_prev = None

        U_hist.append(Uk)
        X_hist.append(f_step_np(Xk, Uk, params, Ts))         # 模型前进一步
        U_prev = Uk

    return {
        "t": np.arange(n_steps + 1) * Ts,
        "X": np.array(X_hist),
        "U": np.array(U_hist),
        "info": info,
    }


def constraint_report(X, U, limits, Ts):
    """约束违反检查（07 §7.5 汇总表）。

    Args:
        X: (n_steps+1, 4) 状态轨迹；U: (n_steps, 3) 执行的控制序列
        limits: dict（含舵机角速度和角加速度约束）

    Returns:
        (ok, viol_dict)：viol_dict 各项为"最大违反量"（≤0 表示满足）
    """
    w_max = limits["w_max"]
    u_delta_max = limits["u_delta_max"]
    delta_max = limits["delta_max"]
    alpha_max = limits["alpha_max"]
    delta_alpha_max = limits["delta_alpha_max"]

    dU = np.diff(U, axis=0, prepend=np.zeros((1, 3)))
    viol = {
        "|ωL|,|ωR| ≤ ωmax": max(np.max(np.abs(U[:, 0:2])) - w_max, 0.0),
        "|uδ| ≤ uδmax": max(np.max(np.abs(U[:, 2])) - u_delta_max, 0.0),
        "|δ| ≤ δmax": max(np.max(np.abs(X[1:, 3])) - delta_max, 0.0),
        "|Δω| ≤ αmax·Ts": max(np.max(np.abs(dU[:, 0:2])) - alpha_max * Ts, 0.0),
        "|Δuδ| ≤ δαmax·Ts": max(
            np.max(np.abs(dU[:, 2])) - delta_alpha_max * Ts, 0.0
        ),
    }
    # 阈值 1e-6：IPOPT 默认 bound_relax_factor=1e-8，边界残差 ≈ 边界值×1e-8 属正常（见 08 §8.3）
    ok = all(v <= 1e-6 for v in viol.values())
    return ok, viol
