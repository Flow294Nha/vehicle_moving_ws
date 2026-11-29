# -*- coding: utf-8 -*-
"""阶段 5 测试：工程化封装与接口验证

运行：python tests/test_stage5.py
检查点：
    0. Params 参数容器（集中管理、字段齐全、接口方法）
    1. RobotState / TargetPose / ActuatorCmd 数据类型转换
    2. NmpcController 闭环（估计器 → 控制器 → 执行器完整接口链）
    3. 预留接口（ROS2 / STM32）明确报 NotImplementedError，不冒充可用
    4. sim/ 兼容层：旧导入路径与 nmpc_controller 为同一实现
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

from nmpc_controller import (  # noqa: E402
    ActuatorCmd,
    GroundTruthStateEstimator,
    NmpcController,
    Params,
    RobotState,
    Ros2Actuator,
    SerialActuator,
    SimActuator,
    TargetPose,
    load_physics,
    load_temporary,
)


def check(name, cond, detail=""):
    tag = "[PASS]" if cond else "[FAIL]"
    print(f"  {tag} {name}" + (f"  -> {detail}" if detail else ""))
    assert cond, f"{name}: {detail}"


print("== 检查点 0：Params 参数容器 ==")
p = load_temporary()
check("机械参数/时域/约束/权重字段齐全",
      p.r > 0 and p.b > 0 and p.a > 0 and p.Ts > 0 and p.N >= 1
      and p.w_max > 0 and p.u_delta_max > 0 and p.delta_max > 0
      and p.alpha_max > 0 and p.delta_alpha_max > 0)
check("mechanical() 返回 [r, b, a]", p.mechanical().shape == (3,))
physics_params = load_physics()
check(
    "physics profile keeps both NMPC channels and disables steering centering",
    not physics_params.steering_stabilizer
    and not physics_params.steering_center_lock
    and physics_params.q_delta == 0.0
    and physics_params.terminal_position_switch > 0.0
    and physics_params.terminal_turn_rate_max > 0.0,
)
check("limits_dict()/weights_dict() 接口",
      set(p.limits_dict()) == {
          "w_max", "u_delta_max", "delta_max", "alpha_max", "delta_alpha_max"
      }
      and len(p.weights_dict()) == 9)
try:
    p.r = 0.1
    check("Params 不可变（frozen）", False)
except Exception:
    check("Params 不可变（frozen）", True)

print("== 检查点 1：数据类型转换 ==")
st = RobotState(1.0, -2.0, 0.5, 0.1)
st2 = RobotState.from_array(st.to_array())
check("RobotState ↔ np.array", (st2.x, st2.y, st2.theta, st2.delta) == (st.x, st.y, st.theta, st.delta))
tg = TargetPose(0.6, 0.3, -1.2)
tg2 = TargetPose.from_array(tg.to_array())
check("TargetPose ↔ np.array", (tg2.x, tg2.y, tg2.theta) == (tg.x, tg.y, tg.theta))
cm = ActuatorCmd(1.5, -2.0, 0.3)
cm2 = ActuatorCmd.from_array(cm.to_array())
check("ActuatorCmd ↔ np.array", (cm2.w_L, cm2.w_R, cm2.u_delta) == (cm.w_L, cm.w_R, cm.u_delta))

print("== 检查点 2：NmpcController 闭环（估计器 → 控制器 → 执行器） ==")
params = load_temporary()
ctrl = NmpcController(params)
ctrl.set_target(TargetPose(0.6, 0.0, 0.0))
est = GroundTruthStateEstimator(RobotState(0.0, 0.0, 0.0, 0.0))
act = SimActuator()
for _ in range(120):
    cmd = ctrl.step(est.state)
    act.send(cmd)
    est.update(cmd, params)
final = est.state
e_pos = math.hypot(final.x - 0.6, final.y)
check("闭环收敛：位置误差 < 0.05 m", e_pos < 0.05, f"e={e_pos:.4f}")
check("执行器收到 120 条指令", len(act.history) == 120)
check("最近指令与控制器输出一致", act.history[-1] == cmd)
check("求解状态已记录且成功",
      ctrl.last is not None
      and ctrl.last["status"] in ("Solve_Succeeded", "Solved_To_Acceptable_Level"),
      f"status={ctrl.last['status'] if ctrl.last else None}")

print("== 检查点 3：预留接口不冒充可用 ==")
for cls in (Ros2Actuator, SerialActuator):
    try:
        cls()
        check(f"{cls.__name__} 明确抛出 NotImplementedError", False)
    except NotImplementedError:
        check(f"{cls.__name__} 明确抛出 NotImplementedError", True)

print("== 检查点 4：sim/ 兼容层与 nmpc_controller 同一实现 ==")
sys.path.insert(0, os.path.join(_ROOT, "sim"))
from kinematics import build_f_step as f_shim  # noqa: E402
from nmpc import NmpcProblem as np_shim  # noqa: E402
from nmpc_controller.kinematics import build_f_step as f_pkg  # noqa: E402
from nmpc_controller.nmpc import NmpcProblem as np_pkg  # noqa: E402
check("sim.kinematics 与 nmpc_controller.kinematics 同一实现", f_shim is f_pkg)
check("sim.nmpc 与 nmpc_controller.nmpc 同一实现", np_shim is np_pkg)

print()
print("阶段 5 全部检查点通过 ✅ —— 五个阶段全部完成。")
