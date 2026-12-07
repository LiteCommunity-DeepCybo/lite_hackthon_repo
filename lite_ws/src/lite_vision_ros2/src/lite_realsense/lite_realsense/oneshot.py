"""一次性取帧状态机（无 ROS 依赖，便于单测）。

为什么要它：RealSense 的点云/深度是**持续话题**，但我们只需要"触发时的一帧"。
节点的做法是"收到服务请求 → 临时订阅 → 等一帧 → 销毁订阅"，本模块只负责
"等一帧"这一步的状态与计时，方便在没有 ROS 的情况下断言超时/首帧语义。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from threading import Event


@dataclass
class OneShot:
    """等待第一条消息；后续消息一律忽略（只需一帧）。"""

    timeout_s: float
    _msg: object | None = field(default=None, repr=False)
    _event: Event = field(default_factory=Event, repr=False)
    _first_at: float | None = None
    started_at: float = field(default_factory=time.monotonic)

    def __post_init__(self) -> None:
        if self.timeout_s < 0:
            raise ValueError(f"timeout_s 不能为负：{self.timeout_s}")

    # --- 生产侧 ---------------------------------------------------------
    def on_message(self, msg: object) -> None:
        """订阅回调调用；只有第一条会被记住。"""
        if self._msg is not None:
            return
        self._msg = msg
        self._first_at = time.monotonic()
        self._event.set()

    # --- 消费侧 ---------------------------------------------------------
    def wait(self) -> tuple[object | None, float]:
        """阻塞到首帧或超时，返回 ``(消息或 None, 实际等待秒数)``。"""
        got = self._event.wait(self.timeout_s)
        waited = time.monotonic() - self.started_at
        if not got:
            return None, waited
        return self._msg, (self._first_at - self.started_at) if self._first_at else waited

    @property
    def message(self) -> object | None:
        return self._msg
