# -*- coding: utf-8 -*-
"""阶段 2 测试：单步预测模型 f_step 数值验证

运行：python tests/test_f_step.py
检查点对应 04_离散时间预测模型.md §4.5，使用模型 v1.2。
"""
import math
import os
import sys

import casadi as ca
import numpy as np

# 控制台编码兜底：Windows 默认 GBK 无法输出数学符号（−、θ、→ 等）
for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, "sim"))
sys.path.insert(0, os.path.join(_ROOT, "config"))

from kinematics import build_f_cont, build_f_step, f_step_np  # noqa: E402
import params_temporary as tp  # noqa: E402 （临时参数，明确标注非实测）

f_cont = build_f_cont()
f_step = build_f_step()

P = np.array([tp.R_WHEEL, tp.B_TRACK, tp.A_OFFSET])
Ts = tp.TS


def check(name, cond, detail=""):
    tag = "[PASS]" if cond else "[FAIL]"
    print(f"  {tag} {name}" + (f"  -> {detail}" if detail else ""))
    assert cond, f"{name}: {detail}"


def s2n(v):
    """casadi DM → float"""
    return float(v)


print("== 检查点 0：符号维度（状态 4 / 控制 3 / 参数 3 / Ts 标量 / 输出 4） ==")
check("f_cont  输入维度  [4, 3, 3]",
      [f_cont.numel_in(i) for i in range(3)] == [4, 3, 3])
check("f_cont  输出维度  4", f_cont.numel_out(0) == 4)
check("f_step  输入维度  [4, 3, 3, 1]",
      [f_step.numel_in(i) for i in range(4)] == [4, 3, 3, 1])
check("f_step  输出维度  4", f_step.numel_out(0) == 4)

print("== 检查点 1：直行（ωL=ωR，uδ=0）→ 沿 θ+δ 方向前进，θ、δ 不变 ==")
X0 = np.array([1.0, 2.0, 0.3, 0.4])
w = 4.0
U = np.array([w, w, 0.0])
X1 = np.array(f_step(X0, U, P, Ts)).ravel()
X1_ref = f_step_np(X0, U, P, Ts)
check("与 NumPy 参考实现一致", np.allclose(X1, X1_ref, atol=1e-12))
v = tp.R_WHEEL * w
exp_x = X0[0] + Ts * v * math.cos(X0[2] + X0[3])
exp_y = X0[1] + Ts * v * math.sin(X0[2] + X0[3])
check("x 沿 θ+δ 方向前进", abs(X1[0] - exp_x) < 1e-12, f"Δx={X1[0]-X0[0]:.6f}")
check("y 沿 θ+δ 方向前进", abs(X1[1] - exp_y) < 1e-12, f"Δy={X1[1]-X0[1]:.6f}")
check("θ 不变", abs(X1[2] - X0[2]) < 1e-12)
check("δ 不变", abs(X1[3] - X0[3]) < 1e-12)

print("== 检查点 2：原地转（ωL=−ωR，uδ=0）→ 只有 θ 变化，O 绕 P 转圈 ==")
X0 = np.array([0.0, 0.0, 0.0, 0.0])
w0 = 3.0
U = np.array([-w0, w0, 0.0])
X1 = np.array(f_step(X0, U, P, Ts)).ravel()
X1_ref = f_step_np(X0, U, P, Ts)
check("与 NumPy 参考实现一致", np.allclose(X1, X1_ref, atol=1e-12))
Omega = tp.R_WHEEL * (w0 - (-w0)) / tp.B_TRACK
check("θ 增量为 Ts·Ω（Ω>0，逆时针）",
      abs(X1[2] - X0[2] - Ts * Omega) < 1e-12, f"Δθ={X1[2]-X0[2]:.6f}")
r_orb = math.hypot(X1[0] - X0[0], X1[1] - X0[1])
check("O 点绕 P 以半径 a 运动：|Δpos| = a·Ω·Ts",
      abs(r_orb - tp.A_OFFSET * Omega * Ts) < 1e-12, f"|Δpos|={r_orb:.6f}")
check("δ 不变", abs(X1[3] - X0[3]) < 1e-12)

print("== 检查点 3：等速打舵（ωL=ωR，uδ≠0）→ 底盘不偏航，轮组世界朝向改变 ==")
X0 = np.array([0.0, 0.0, 0.0, 0.2])
w = 4.0
ud = 0.5
U = np.array([w, w, ud])
X1 = np.array(f_step(X0, U, P, Ts)).ravel()
X1_ref = f_step_np(X0, U, P, Ts)
check("与 NumPy 参考实现一致", np.allclose(X1, X1_ref, atol=1e-12))
check("θ 不变（θ̇=Ω=0）", abs(X1[2] - X0[2]) < 1e-12,
      f"Δθ={X1[2]-X0[2]:.6f}")
phi0 = X0[2] + X0[3]
phi1 = X1[2] + X1[3]
check("轮组世界朝向 φ=θ+δ 增加 Ts·uδ",
      abs((phi1 - phi0) - Ts * ud) < 1e-12,
      f"Δφ={phi1-phi0:.6f}")

print("== 检查点 4：仅舵机动作（ωL=ωR=0，uδ≠0）→ 底盘静止，仅 δ 变化 ==")
X0 = np.array([0.5, -0.3, 0.8, 0.1])
ud = 0.6
U = np.array([0.0, 0.0, ud])
X1 = np.array(f_step(X0, U, P, Ts)).ravel()
X1_ref = f_step_np(X0, U, P, Ts)
check("与 NumPy 参考实现一致", np.allclose(X1, X1_ref, atol=1e-12))
check("θ̇ = 0（底盘不偏航）", abs(X1[2] - X0[2]) < 1e-12)
check("x 不变（O 静止）", abs(X1[0] - X0[0]) < 1e-12)
check("y 不变（O 静止）", abs(X1[1] - X0[1]) < 1e-12)
check("δ 增量为 Ts·uδ", abs((X1[3] - X0[3]) - Ts * ud) < 1e-12,
      f"Δδ={X1[3]-X0[3]:.6f}")

print("== 检查点 5：随机输入交叉对照（CasADi 符号 vs NumPy 参考实现） ==")
rng = np.random.default_rng(20261111)
max_err = 0.0
for _ in range(2000):
    Xr = rng.uniform(-2, 2, 4)
    Ur = rng.uniform(-5, 5, 3)
    Pr = rng.uniform(0.02, 0.5, 3)
    Tsr = rng.uniform(0.001, 0.2)
    A = np.array(f_step(Xr, Ur, Pr, Tsr)).ravel()
    B = f_step_np(Xr, Ur, Pr, Tsr)
    max_err = max(max_err, float(np.max(np.abs(A - B))))
check("2000 组随机样本最大误差 < 1e-12", max_err < 1e-12,
      f"max_err={max_err:.3e}")

print("== 检查点 6：可微性冒烟测试（为阶段 3 IPOPT 做准备） ==")
Xs = ca.MX.sym("Xs", 4)
Us = ca.MX.sym("Us", 3)
Ps = ca.MX.sym("Ps", 3)
Tss = ca.MX.sym("Tss")
Xout = f_step(Xs, Us, Ps, Tss)
J = ca.Function("J", [Xs, Us, Ps, Tss], [ca.jacobian(Xout, ca.vertcat(Xs, Us))])
X0v = np.array([0.1, -0.2, 0.3, 0.4])
U0v = np.array([1.0, -2.0, 0.5])
Pv = np.array([tp.R_WHEEL, tp.B_TRACK, tp.A_OFFSET])
Jv = np.array(J(X0v, U0v, Pv, Ts))
check("jacobian(∂X_next/∂[X,U]) 形状为 (4, 7) 且全部有限",
      Jv.shape == (4, 7) and np.all(np.isfinite(Jv)))

print()
print("阶段 2 全部检查点通过 ✅ —— 可进入阶段 3（建立 NMPC 优化问题）。")
