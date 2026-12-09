"""标定结束：弹 RViz，显示当前 URDF 的全部 link/joint 坐标系 + 头部 RGB 光心。

- 栈已停，joint_states 用零位（仅用于显示坐标轴，不代表实际姿态）；
- head_camera_optical_frame 的偏移从 wrist_camera_handeye.json 的 head 段读取，
  没有就跳过；不把任何标定数值写死在本文件。
"""
from __future__ import annotations

import json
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


from launch import LaunchDescription
from launch.actions import ExecuteProcess, Shutdown
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.environ.get("LITE_WS")
if not WS:
    _d = os.path.dirname(os.path.abspath(__file__))
    while _d != "/":
        if os.path.isdir(os.path.join(_d, "src")) and os.path.isdir(os.path.join(_d, "install")):
            WS = _d
            break
        _d = os.path.dirname(_d)
    WS = WS or os.environ.get("LITE_WS") or _ws_from_here()
URDF = os.environ.get("LITE_URDF", os.path.join(
    WS, "src/Lite_IK_node/config/model/lite_000_asm.urdf"))
GP = os.environ.get("LITE_GRASP_PKG", os.path.join(WS, ".dsh/skills/lite-grasp"))
HE_JSON = os.environ.get("LITE_CALIB_JSON", os.path.join(GP, "config/wrist_camera_handeye.json"))


def head_optical():
    """返回 RGB 光心相对 head_camera_link 的**局部平移**（不是世界坐标）。"""
    if not os.path.exists(HE_JSON):
        return None
    try:
        off = json.load(open(HE_JSON)).get("head", {}).get("rgb_optical_offset_m")
    except Exception:
        return None
    return off if off and len(off) == 3 else None


def generate_launch_description():
    with open(URDF) as fh:
        desc = fh.read()
    actions = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="robot_state_publisher", parameters=[{"robot_description": desc}]),
        ExecuteProcess(cmd=["python3", os.path.join(HERE, "show_frames_joints.py")],
                       output="screen"),
    ]
    t = head_optical()
    if t:
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="head_optical_frame_tf",
            arguments=["--x", f"{t[0]:.6f}", "--y", f"{t[1]:.6f}", "--z", f"{t[2]:.6f}",
                       "--frame-id", "head_camera_link",
                       "--child-frame-id", "head_camera_optical_frame"]))
    actions.append(Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["--fullscreen", "-d", os.path.join(HERE, "show_frames.rviz")],
        output="screen", on_exit=Shutdown()))
    return LaunchDescription(actions)
