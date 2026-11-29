# -*- coding: utf-8 -*-
"""兼容层：核心实现已迁移到 nmpc_controller 包（阶段 5 工程化）。

阶段 2 测试（tests/test_f_step.py）与阶段 4 仿真（sim/closed_loop.py）
通过本模块的旧导入路径继续工作。新代码请直接 import nmpc_controller。
"""

from nmpc_controller.kinematics import build_f_cont, build_f_step, f_step_np  # noqa: F401
