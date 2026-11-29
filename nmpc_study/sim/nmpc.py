# -*- coding: utf-8 -*-
"""兼容层：核心实现已迁移到 nmpc_controller 包（阶段 5 工程化）。

阶段 3 测试（tests/test_nmpc.py）通过本模块的旧导入路径继续工作。
新代码请直接 import nmpc_controller。
"""

from nmpc_controller.nmpc import NmpcProblem, wrap_err  # noqa: F401
