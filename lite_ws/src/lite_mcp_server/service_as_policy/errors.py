"""工具层的拒绝语义：一律走异常 → ``tools.py`` 折成 ``{"ok": false, "reason": ...}``。"""

from __future__ import annotations


class CommandRejected(Exception):
    """指令在当前状态下不被接受（未 arm、超限、参数非法……）。"""


class NotArmed(CommandRejected):
    """没有先 arm（agent 不能静默动机器人）。"""


class TargetExpired(CommandRejected):
    """目标已过期（agent 长时间没来更新）。"""
