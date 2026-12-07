# Copyright (c) 2026
# lite_bringup —— Lite 机器人启动编排（仅 launch/config，**无 Python 节点**）
#
# ⚠️ 本包曾提供一个上层聚合节点 lite_mode_mux。
#
#    该节点的职责（整机切模式 + 逐臂汇总结果）已由 lite_bridge 包的
#    bridge_node（C++ 独立节点）**完整吸收并扩展**：
#      · 改用原子原语 ~/enable / ~/disable（同步、无策略判断）
#      · 新增 /safety_status 订阅与故障自动降级
#      · 整机 CSP 直控分发（/lite_bridge/csp_command → /<arm>/csp_command）
#
#    为避免"两个模式入口并存"—— 那会让驱动内部状态机**谎报**
#    （旧入口异步、新原语同步，两者写同一个 machine_）—— lite_mode_mux
#    源码已移至 deprecated/lite_mode_mux.py.deprecated，并**移除 console
#    entry point**（不移除的话 `ros2 run lite_bringup lite_mode_mux` 会
#    指向一个不存在的模块）。

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lite_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TeamLite DeepCybo',
    maintainer_email='teamlite@example.com',
    description='Lite 机器人启动编排（仅 launch/config）',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # lite_mode_mux 已移除 —— 整机模式入口见 lite_bridge 包。
        ],
    },
)
