"""让 pytest 能直接找到同级的 robot_utils 包。

没有这一层时，pytest 只把 test/ 目录塞进 sys.path，
`import robot_utils` 会失败 —— 除非你已经在 Jetson 上 colcon install 过。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
