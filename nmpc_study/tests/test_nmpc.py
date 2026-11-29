# -*- coding: utf-8 -*-
"""阶段 3 测试：NMPC 优化问题验证

运行：python tests/test_nmpc.py
检查点对应 09_开发任务五阶段.md 阶段 3 与 07_执行器约束.md §7.5。
"""
import math
import os
import sys

import casadi as ca
import numpy as np

for _s in (sys.stdout, sys.stderr):          # Windows GBK 控制台兜底
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, "sim"))
sys.path.insert(0, os.path.join(_ROOT, "config"))

from nmpc import NmpcProblem  # noqa: E402
import params_temporary as tp  # noqa: E402 （临时参数，明确标注非实测）

P = np.array([tp.R_WHEEL, tp.B_TRACK, tp.A_OFFSET])

WEIGHTS = {
    "q_p": tp.Q_P,
    "q_theta": tp.Q_THETA,
    "q_delta": tp.Q_DELTA,
    "q_cross": tp.Q_CROSS,
    "r_L": tp.R_WL,
    "r_R": tp.R_WR,
    "r_delta": tp.R_UD,
    "S": tp.S_DIAG,
    "Qf": tp.QF_DIAG,
}
LIMITS = {
    "w_max": tp.W_MAX,
    "u_delta_max": tp.U_DELTA_MAX,
    "delta_max": tp.DELTA_MAX,
    "alpha_max": tp.ALPHA_MAX,
    "delta_alpha_max": tp.DELTA_ALPHA_MAX,
}
OK_STATUS = ("Solve_Succeeded", "Solved_To_Acceptable_Level")


def check(name, cond, detail=""):
    tag = "[PASS]" if cond else "[FAIL]"
    print(f"  {tag} {name}" + (f"  -> {detail}" if detail else ""))
    assert cond, f"{name}: {detail}"


def wrap_np(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


print("== 检查点 0：问题构建与维度 ==")
prob = NmpcProblem(tp.N_HORIZON, WEIGHTS, LIMITS, tp.TS, ipopt_opts=tp.IPOPT_OPTS)
check("优化变量维度 = 3N", prob.w.size1() == 3 * tp.N_HORIZON)
check("约束 g 维度 = 4N（每步 δ + ΔωL + ΔωR + Δuδ）",
      prob.lbg.size1() == 4 * tp.N_HORIZON)
check(
    "参数 p 维度 = 16（X0 4 + 目标 3 + path_start 2 + U_prev 3 + P 3 + Ts 1）",
    prob.p.size1() == 16,
)

print("== 检查点 1：可达目标求解（原点 → [0.2, 0.1]，朝向 0.3 rad） ==")
X0 = np.array([0.0, 0.0, 0.0, 0.0])
target = np.array([0.2, 0.1, 0.3])
U_prev = np.zeros(3)
res = prob.solve(X0, target, U_prev, P, tp.TS)
check("IPOPT 返回成功", res["status"] in OK_STATUS,
      f"status={res['status']}, iter={res['iter']}, f={res['f']:.4f}")
XN = res["X"][-4:]
e_pos = math.hypot(XN[0] - target[0], XN[1] - target[1])
e_th = abs(wrap_np(XN[2] - target[2]))
e0 = math.hypot(target[0], target[1])
print(f"      初始距离 = {e0:.3f} m，终端位置误差 = {e_pos:.4f} m，终端朝向误差 = {e_th:.4f} rad")
# 说明：有限时域 + 控制惩罚下，单次开环求解的最优点会停在"继续走不划算"的位置，
# 因此这里只断言显著接近目标；真正的"到位"由阶段 4 的滚动时域闭环验证（08 §8.2）。
check("终端位置误差 < 初始距离的 60%（显著接近）", e_pos < 0.6 * e0)
check("终端朝向误差 < 0.15 rad", e_th < 0.15)

print("== 检查点 2：约束满足（07 §7.5 汇总表逐项核对） ==")
# IPOPT 默认 bound_relax_factor=1e-8，边界残差 ≈ 边界值×1e-8（如 6×1e-8）属正常，阈值取 1e-6
w = res["w"]
g = res["g"]
X = res["X"]
lbw = np.array(prob.lbw).ravel(); ubw = np.array(prob.ubw).ravel()
lbg = np.array(prob.lbg).ravel(); ubg = np.array(prob.ubg).ravel()
v_w = max(float(np.max(lbw - w + 1e-9)), float(np.max(w - ubw + 1e-9)))
v_g = max(float(np.max(lbg - g + 1e-9)), float(np.max(g - ubg + 1e-9)))
delta_traj = X[3::4]
v_delta = max(float(np.max(-tp.DELTA_MAX - delta_traj + 1e-9)),
              float(np.max(delta_traj - tp.DELTA_MAX + 1e-9)))
check("电机转速/舵机角速度盒式约束满足（<1e-6）", v_w < 1e-6, f"max viol={v_w:.2e}")
check("舵机角度/电机加速度/舵机角加速度 g 约束满足（<1e-6）",
      v_g < 1e-6, f"max viol={v_g:.2e}")
check("状态轨迹中 δ 全程在 [−δmax, δmax] 内", v_delta < 1e-6, f"max viol={v_delta:.2e}")
print(f"      |ω| max={np.max(np.abs(w[0::3])):.3f}, |uδ| max={np.max(np.abs(w[2::3])):.3f}, "
      f"|δ| max={np.max(np.abs(delta_traj)):.3f}")

print("== 检查点 3：求解器复用（同一问题换目标再解，滚动时域的用法） ==")
target2 = np.array([0.1, -0.15, -0.4])
U_prev2 = w[0:3]                       # 模拟上一周期执行了 U(0)
res2 = prob.solve(np.array([0.05, 0.05, 0.2, 0.1]), target2, U_prev2, P, tp.TS)
check("第二次求解成功", res2["status"] in OK_STATUS,
      f"status={res2['status']}, iter={res2['iter']}")
g2 = res2["g"]
v_g2 = max(float(np.max(lbg - g2 + 1e-9)), float(np.max(g2 - ubg + 1e-9)))
check("第二次求解约束仍满足", v_g2 < 1e-6, f"max viol={v_g2:.2e}")

print("== 检查点 4：配置可变（N=10、更小 ωmax、不同权重，全部重新构建） ==")
w2 = dict(WEIGHTS, q_p=25.0, q_theta=8.0, Qf=(80.0, 80.0, 30.0))
lim2 = dict(LIMITS, w_max=4.0, delta_max=0.8)
prob2 = NmpcProblem(10, w2, lim2, tp.TS, ipopt_opts=tp.IPOPT_OPTS)
res3 = prob2.solve(np.zeros(4), np.array([0.08, 0.05, 0.2]), np.zeros(3), P, tp.TS)
check("N=10 问题构建并求解成功", res3["status"] in OK_STATUS,
      f"status={res3['status']}, iter={res3['iter']}")
# 本检查点只验证"N/限值/权重全部可配置且能求解"；运动质量取决于权重配比，不在此断言
g3 = res3["g"]
lbg3 = np.array(prob2.lbg).ravel(); ubg3 = np.array(prob2.ubg).ravel()
v_g3 = max(float(np.max(lbg3 - g3 + 1e-9)), float(np.max(g3 - ubg3 + 1e-9)))
check("N=10 解满足约束（<1e-6）", v_g3 < 1e-6, f"max viol={v_g3:.2e}")
XN3 = res3["X"][-4:]
e_pos3 = math.hypot(XN3[0] - 0.08, XN3[1] - 0.05)
print(f"      （信息）N=10 终端位置误差 = {e_pos3:.4f} m（初始 {math.hypot(0.08, 0.05):.4f} m）")

print("== 检查点 5：超出时域可达范围的目标仍应可行收敛（不要求误差小） ==")
res4 = prob.solve(np.zeros(4), np.array([0.8, 0.5, 0.0]), np.zeros(3), P, tp.TS)
check("远目标求解仍返回成功（可行）", res4["status"] in OK_STATUS,
      f"status={res4['status']}, iter={res4['iter']}")
XN4 = res4["X"][-4:]
print(f"      远目标终端位置误差 = {math.hypot(XN4[0]-0.8, XN4[1]-0.5):.3f} m（预期偏大，仅作参考）")

print()
print("阶段 3 全部检查点通过 ✅ —— 可进入阶段 4（数值仿真与闭环验证）。")
