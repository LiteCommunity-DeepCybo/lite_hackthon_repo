"""执行出口：只有基类。具体实现（ROS2 / Lite 运控）在 ``integrations/``。"""

from .base import CommandSink

__all__ = ["CommandSink"]
