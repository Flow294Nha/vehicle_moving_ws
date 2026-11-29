# -*- coding: utf-8 -*-
"""阶段 4 可视化扩展：闭环轨迹 GIF 动画（sim/plotting.py 静态图的补充）

把 closed_loop.simulate() 记录的轨迹逐帧重放为 GIF：
    - 底盘   ：矩形，位置 (x, y)，朝向 θ
    - 舵轮组 ：矩形，位置 (x + a·cosθ, y + a·sinθ)，朝向 θ + δ（体现 03 §3.8 修正模型）
    - 已走轨迹拖尾、完整轨迹淡线、起点、目标、时间戳

运行（在 nmpc_study 目录下）：
    .venv\\Scripts\\python.exe sim\\animate.py        # 全部 4 个场景
    .venv\\Scripts\\python.exe sim\\animate.py 2      # 只做第 2 个场景（原地转向）

输出：figures/sc_{i}_anim.gif（PillowWriter 编码，不依赖 ffmpeg）

⚠️ CHASSIS_L / CHASSIS_W 仅为显示用临时外形尺寸，**不是机械参数**（开发原则 #2/#6），
   有意不放进 config/params_temporary.py，避免与 r/b/a 等真参数混淆。
"""

import math
import os
import sys

import matplotlib
matplotlib.use("Agg")  # 无窗口后端，仅落盘
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Rectangle

for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
sys.path.insert(0, _ROOT)
sys.path.insert(0, os.path.join(_ROOT, "config"))

import params_temporary as tp  # noqa: E402 （临时参数，明确标注非实测）
from closed_loop import simulate  # noqa: E402
from scenarios import P, SCENARIOS, make_problem  # noqa: E402

# 中文字体（与 sim/plotting.py 保持一致）
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

# ---------------- 显示配置（仅显示用，非机械参数） ----------------
CHASSIS_L = 0.45  # 底盘显示长度 [m]（⚠️ 仅显示，临时值）
CHASSIS_W = 0.30  # 底盘显示宽度 [m]（⚠️ 仅显示，临时值）
FPS = 20          # GIF 帧率
DPI = 100         # 输出分辨率
FIG_DIR = os.path.join(_ROOT, "figures")

# 舵轮组显示尺寸由机械参数推导，避免凭空造数（开发原则 #2）：
WG_W = tp.B_TRACK + 2.0 * tp.R_WHEEL  # 宽度 = 轮距 + 两个轮径
WG_L = 2.4 * tp.R_WHEEL               # 长度 = 略大于一个轮径


def make_gif(res, target, title, out_path, fps=FPS, dpi=DPI):
    """把一次闭环仿真的记录重放为 GIF。res 为 closed_loop.simulate() 的返回 dict。"""
    X = res["X"]
    t = res["t"]
    a = P[2]

    fig, ax = plt.subplots(figsize=(6.4, 4.8))

    # ---- 视角范围：覆盖轨迹与目标，最小跨度 0.4 m（原地转向场景轨迹近乎一个点） ----
    xs = np.concatenate([X[:, 0], target[:1]])
    ys = np.concatenate([X[:, 1], target[1:2]])
    cx, cy = (xs.min() + xs.max()) / 2.0, (ys.min() + ys.max()) / 2.0
    span = max(xs.max() - xs.min(), ys.max() - ys.min(), 0.4) / 2.0 + 0.15
    ax.set_xlim(cx - span, cx + span)
    ax.set_ylim(cy - span, cy + span)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    ax.grid(True, ls="--", alpha=0.5)

    # ---- 静态元素：目标 / 起点 / 完整轨迹淡线 ----
    ax.plot(target[0], target[1], "r*", ms=16, label="目标")
    ax.plot(X[0, 0], X[0, 1], "go", ms=8, label="起点")
    ax.plot(X[:, 0], X[:, 1], "-", lw=1.0, color="tab:blue", alpha=0.3, label="完整轨迹")

    # ---- 动态元素：底盘 + 舵轮组（xy 为左下锚点，rotation_point="center" 绕自身中心旋转） ----
    path_line, = ax.plot([], [], "-", lw=1.5, color="tab:blue", label="已走轨迹")
    chassis = Rectangle(
        (X[0, 0] - CHASSIS_L / 2, X[0, 1] - CHASSIS_W / 2), CHASSIS_L, CHASSIS_W,
        angle=math.degrees(X[0, 2]), rotation_point="center",
        color="tab:blue", alpha=0.9, label="底盘",
    )
    ax.add_patch(chassis)
    wx0 = X[0, 0] + a * math.cos(X[0, 2])
    wy0 = X[0, 1] + a * math.sin(X[0, 2])
    wheel = Rectangle(
        (wx0 - WG_L / 2, wy0 - WG_W / 2), WG_L, WG_W,
        angle=math.degrees(X[0, 2] + X[0, 3]), rotation_point="center",
        color="tab:orange", alpha=0.95, label="舵轮组",
    )
    ax.add_patch(wheel)
    time_text = ax.text(0.02, 0.95, "t = 0.00 s", transform=ax.transAxes, va="top")

    ax.legend(loc="lower right", fontsize=8)

    def update(i):
        x, y, theta, delta = X[i]
        chassis.set_xy((x - CHASSIS_L / 2, y - CHASSIS_W / 2))
        chassis.angle = math.degrees(theta)
        wx, wy = x + a * math.cos(theta), y + a * math.sin(theta)
        wheel.set_xy((wx - WG_L / 2, wy - WG_W / 2))
        wheel.angle = math.degrees(theta + delta)
        path_line.set_data(X[: i + 1, 0], X[: i + 1, 1])
        time_text.set_text(f"t = {t[i]:.2f} s")
        return chassis, wheel, path_line, time_text

    anim = FuncAnimation(fig, update, frames=len(X), interval=1000.0 / fps, blit=False)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    anim.save(out_path, writer=PillowWriter(fps=fps), dpi=dpi)
    plt.close(fig)


def main():
    idxs = range(len(SCENARIOS))
    if len(sys.argv) > 1:
        idxs = [int(sys.argv[1]) - 1]

    prob = make_problem()
    print(f"NMPC 问题已构建：N={tp.N_HORIZON}, Ts={tp.TS}s（全部为临时值）")
    print()

    for idx in idxs:
        name, X0, target, n_steps, _e_pos_th, _e_th_th = SCENARIOS[idx]
        print(f"== 场景：{name}（{n_steps} 步，共 {n_steps * tp.TS:.1f}s）==")
        res = simulate(prob, np.array(X0, float), np.array(target, float), P, tp.TS, n_steps)
        out_path = os.path.join(FIG_DIR, f"sc_{idx + 1}_anim.gif")
        make_gif(res, np.array(target, float), f"{name}（临时参数仿真）", out_path)
        print(f"  动画已保存：{out_path}（{len(res['t'])} 帧 @ {FPS} fps）")
        print()

    print("GIF 动画生成完成 ✅（figures/ 目录）")


if __name__ == "__main__":
    main()
