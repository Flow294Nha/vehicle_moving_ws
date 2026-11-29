"""命令行入口，用于快速自检：robot-utils --demo"""
import argparse

from robot_utils import __version__
from robot_utils.math_utils import normalize_to_range, quaternion_from_yaw, wrap_to_pi


def main() -> int:
    parser = argparse.ArgumentParser(prog="robot-utils", description="robot_utils 自检")
    parser.add_argument("--version", action="store_true", help="打印版本")
    parser.add_argument("--demo", action="store_true", help="跑一组固定样例")
    args = parser.parse_args()

    if args.version:
        print(__version__)
        return 0

    if args.demo:
        print(f"wrap_to_pi(3.5)      = {wrap_to_pi(3.5):.4f}")
        print(f"quaternion_from_yaw  = {quaternion_from_yaw(1.57)}")
        print(f"battery 11.1V        = {normalize_to_range(11.1, 9.0, 12.6):.2%}")
        return 0

    parser.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
