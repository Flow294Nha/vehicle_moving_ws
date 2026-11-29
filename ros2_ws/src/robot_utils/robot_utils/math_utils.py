"""基础数学工具。

只用标准库，方便在任意平台上验证算法。
"""
import math


def clamp(value: float, low: float, high: float) -> float:
    """把 value 限制在 [low, high] 区间内。"""
    if low > high:
        raise ValueError(f"low({low}) 不能大于 high({high})")
    return max(low, min(high, value))


def wrap_to_pi(angle: float) -> float:
    """把任意弧度角折算到 (-pi, pi]。"""
    wrapped = math.fmod(angle + math.pi, 2.0 * math.pi)
    if wrapped <= 0.0:
        wrapped += 2.0 * math.pi
    return wrapped - math.pi


def quaternion_from_yaw(yaw: float) -> tuple:
    """绕 Z 轴旋转 yaw 对应的四元数 (x, y, z, w)。"""
    half = yaw * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """从四元数取绕 Z 轴的偏航角。"""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_to_range(value: float, low: float, high: float) -> float:
    """把值线性映射到 [0, 1]，用于把原始传感器读数转成百分比。"""
    if high <= low:
        raise ValueError("high 必须大于 low")
    return clamp((value - low) / (high - low), 0.0, 1.0)
