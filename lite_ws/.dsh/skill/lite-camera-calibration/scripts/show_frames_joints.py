#!/usr/bin/env python3
"""标定结束可视化用：给 robot_state_publisher 发零位 joint_states。

标定结束后栈已停，没有真实关节状态；这里只用于让 RViz 把 URDF 的
link/joint 坐标系画出来，零位不代表机器人实际姿态。
"""
import os

def _ws_from_here():
    """工作区根：从本脚本所在位置向上找含 `src/`+`install/` 的目录（不写死家目录）。"""
    import os as _os
    d = _os.path.dirname(_os.path.abspath(__file__))
    while True:
        if _os.path.isdir(_os.path.join(d, "src")) and _os.path.isdir(_os.path.join(d, "install")):
            return d
        nd = _os.path.dirname(d)
        if nd == d:
            return _os.path.expanduser("~/lite_ws")
        d = nd

import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

WS = os.environ.get("LITE_WS") or _ws_from_here()
URDF = os.environ.get("LITE_URDF", os.path.join(
    WS, "src/Lite_IK_node/config/model/lite_000_asm.urdf"))

root = ET.parse(URDF).getroot()
NAMES = [j.get("name") for j in root.findall("joint") if j.get("type") != "fixed"]

rclpy.init()
node = Node("calib_show_frames_joints")
pub = node.create_publisher(JointState, "/joint_states", 10)


def tick():
    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "world_root"
    msg.name = NAMES
    msg.position = [0.0] * len(NAMES)
    pub.publish(msg)


node.create_timer(0.1, tick)
tick()
rclpy.spin(node)
