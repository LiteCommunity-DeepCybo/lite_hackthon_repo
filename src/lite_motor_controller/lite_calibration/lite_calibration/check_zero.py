# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""只读工具：查看各电机当前 mechPos（不做任何修改）。

用法：
    ros2 run lite_calibration check_zero can0 11 12 13
"""

import argparse
import sys

from .calibration import CalibrationError
from .zeroing import check_positions


def main() -> None:
    """打印指定电机的当前机械位置。"""
    parser = argparse.ArgumentParser(
        description='只读显示电机 mechPos（不修改任何东西）')
    parser.add_argument('interface', help='SocketCAN 接口，如 can0')
    parser.add_argument('can_ids', nargs='+', type=int, help='CAN ID 列表')
    args = parser.parse_args()

    try:
        print(check_positions(args.interface, args.can_ids), end='')
    except CalibrationError as exc:
        print(f'读取失败: {exc}', file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    main()
