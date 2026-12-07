"""`service_as_policy`：把 agent 的稀疏指令（~0.01 Hz）变成运控层要的 30 Hz 目标流。

分层：

    MCP tools (mcp_server.py)           ← 给 agent 的工具面
        └─ tools.py                     ← 框架无关、返回 JSON 的工具函数
             └─ session.py              ← 目标状态机：arm/disarm/目标/夹爪/过期
                  ├─ ramp.py            ← 速度限幅插值（位置 lerp / 姿态 slerp / 关节线性）
                  └─ sources.py         ← dcpolicy.ActionSource：每拍产一个 ActionPacket
     runtime.py                         ← 30 Hz tick：ControlLoop + MoveControllerSink
     ros_adapter.py                     ← rclpy 注入式适配（订阅/发布/状态）
"""

from .errors import CommandRejected, NotArmed, TargetExpired
from .session import MotionSession
from .types import JointTarget, PoseTarget

__all__ = [
    "CommandRejected",
    "JointTarget",
    "MotionSession",
    "NotArmed",
    "PoseTarget",
    "TargetExpired",
]
