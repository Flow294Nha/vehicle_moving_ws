# -*- coding: utf-8 -*-
"""阶段 4 测试：滚动时域闭环数值仿真

运行：python tests/test_closed_loop.py
场景对应 09_开发任务五阶段.md 阶段 4：
    直线运动 / 原地转向（万向轮支撑已确认可行，11.1 A6/A9）/ 斜向移动 / 带方向约束到达

每个场景：闭环仿真 → 检查最终误差 → 检查全程约束 → 统计求解器状态 → 绘图保存到 figures/。
"""
import math
import os
import sys

import numpy as np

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

from closed_loop import OK_STATUS, constraint_report, simulate  # noqa: E402
from plotting import plot_scenario, wrap  # noqa: E402
from scenarios import LIMITS, P, SCENARIOS, make_problem  # noqa: E402
import params_temporary as tp  # noqa: E402 （临时参数，明确标注非实测）

FIG_DIR = os.path.join(_ROOT, "figures")


def check(name, cond, detail=""):
    tag = "[PASS]" if cond else "[FAIL]"
    print(f"  {tag} {name}" + (f"  -> {detail}" if detail else ""))
    assert cond, f"{name}: {detail}"


prob = make_problem()
print(f"NMPC 问题已构建：N={tp.N_HORIZON}, Ts={tp.TS}s, ωmax={tp.W_MAX}, δmax={tp.DELTA_MAX}, "
      f"uδmax={tp.U_DELTA_MAX}, αmax={tp.ALPHA_MAX}, "
      f"δαmax={tp.DELTA_ALPHA_MAX}（全部为临时值）")
print()

for idx, (name, X0, target, n_steps, e_pos_th, e_th_th) in enumerate(SCENARIOS, start=1):
    print(f"== 场景：{name}（{n_steps} 步，共 {n_steps * tp.TS:.1f}s）==")
    res = simulate(prob, np.array(X0), np.array(target), P, tp.TS, n_steps)

    Xf = res["X"][-1]
    e_pos = math.hypot(Xf[0] - target[0], Xf[1] - target[1])
    e_th = abs(wrap(Xf[2] - target[2]))
    check(f"闭环到达：位置误差 {e_pos:.4f} m < {e_pos_th}", e_pos < e_pos_th)
    check(f"闭环到达：朝向误差 {e_th:.4f} rad < {e_th_th}", e_th < e_th_th)

    ok, viol = constraint_report(res["X"], res["U"], LIMITS, tp.TS)
    check("全程约束满足（07 §7.5）", ok,
          "; ".join(f"{k}: {v:.2e}" for k, v in viol.items() if v > 1e-9))

    statuses = [i["status"] for i in res["info"]]
    n_ok = sum(1 for s in statuses if s in OK_STATUS)
    n_fail = len(statuses) - n_ok
    iters = [i["iter"] for i in res["info"]]
    t_wall = [i["t_wall"] for i in res["info"]]
    print(f"      求解统计：成功 {n_ok}/{len(statuses)}，失败 {n_fail}，"
          f"平均迭代 {np.mean(iters):.1f}，单步平均耗时 {np.mean(t_wall) * 1000:.1f} ms")
    check("求解器失败次数 ≤ 步数 10%（兜底策略生效）", n_fail <= 0.1 * n_steps)

    plot_scenario(res["t"], res["X"], res["U"], np.array(target),
                  f"{name}（临时参数仿真）", FIG_DIR, f"sc_{idx}")
    print()

print(f"轨迹/误差/控制量曲线已保存到 {FIG_DIR}")
print()
print("阶段 4 全部检查点通过 ✅ —— 可进入阶段 5（工程化封装与接口设计）。")
