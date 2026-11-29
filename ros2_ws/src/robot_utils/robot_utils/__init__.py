"""纯逻辑工具库：不 import rclpy，不 import numpy。

这样同一份代码在 Jetson、WSL2、x86 容器、甚至 Windows 本机都能跑，
单元测试不需要 ROS 环境，也不需要真实硬件。
"""
__version__ = "0.1.0"
