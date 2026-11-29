# -*- coding: utf-8 -*-
"""阶段 4 绘图工具：轨迹 / 误差 / 控制量曲线（保存 PNG，Agg 后端无窗口）"""

import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Windows 中文字体
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def plot_scenario(t, X, U, target, title, out_dir, name):
    """为一个场景绘制 3 张图：轨迹、误差、控制量（含 δ）。"""
    os.makedirs(out_dir, exist_ok=True)

    # ---- 图 1：轨迹（含朝向箭头） ----
    fig, ax = plt.subplots(figsize=(6.4, 4.8))
    ax.plot(X[:, 0], X[:, 1], "-", lw=1.5, color="tab:blue", label="AGV 轨迹")
    ax.plot(X[0, 0], X[0, 1], "go", ms=8, label="起点")
    ax.plot(target[0], target[1], "r*", ms=16, label="目标")
    step = max(1, len(X) // 20)
    for i in range(0, len(X), step):
        ax.annotate(
            "",
            xy=(X[i, 0] + 0.035 * math.cos(X[i, 2]), X[i, 1] + 0.035 * math.sin(X[i, 2])),
            xytext=(X[i, 0], X[i, 1]),
            arrowprops=dict(arrowstyle="->", color="gray", lw=0.8),
        )
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    ax.legend()
    ax.grid(True, ls="--", alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f"{name}_trajectory.png"), dpi=130)
    plt.close(fig)

    # ---- 图 2：位置误差与朝向误差 ----
    e_pos = np.hypot(X[:, 0] - target[0], X[:, 1] - target[1])
    e_th = np.array([abs(wrap(a - target[2])) for a in X[:, 2]])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(6.4, 5.6), sharex=True)
    a1.plot(t, e_pos, color="tab:red")
    a1.set_ylabel("位置误差 [m]")
    a1.set_title("位置误差")
    a1.grid(True, ls="--", alpha=0.5)
    a2.plot(t, e_th, color="tab:orange")
    a2.set_ylabel("朝向误差 [rad]")
    a2.set_title("朝向误差")
    a2.set_xlabel("时间 [s]")
    a2.grid(True, ls="--", alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f"{name}_errors.png"), dpi=130)
    plt.close(fig)

    # ---- 图 3：控制量（轮速 / 舵机角速度 / 舵机角） ----
    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(6.4, 7.2), sharex=True)
    a1.plot(t[:-1], U[:, 0], label="ωL", lw=1.2)
    a1.plot(t[:-1], U[:, 1], label="ωR", lw=1.2)
    a1.set_ylabel("轮速 [rad/s]")
    a1.legend(ncol=2)
    a1.grid(True, ls="--", alpha=0.5)
    a2.plot(t[:-1], U[:, 2], color="tab:green", lw=1.2)
    a2.set_ylabel("舵机角速度 uδ [rad/s]")
    a2.grid(True, ls="--", alpha=0.5)
    a3.plot(t, X[:, 3], color="tab:purple", lw=1.2)
    a3.set_ylabel("舵机角 δ [rad]")
    a3.set_xlabel("时间 [s]")
    a3.grid(True, ls="--", alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f"{name}_controls.png"), dpi=130)
    plt.close(fig)
