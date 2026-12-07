"""时钟：所有时间比较只走这里，测试里换成 FakeClock 即可做超龄/滞后测试。"""

from __future__ import annotations

import time
from typing import Protocol, runtime_checkable


@runtime_checkable
class Clock(Protocol):
    """单调时钟。绝不使用 wall clock：NTP 跳变会让"超龄"判断发疯。"""

    @property
    def domain(self) -> str: ...

    def now(self) -> float: ...


class MonotonicClock:
    """进程单调时钟；``domain`` 用于跨进程时区分时钟域。"""

    def __init__(self, domain: str = "control") -> None:
        self._domain = domain
        self._t0 = time.monotonic()

    @property
    def domain(self) -> str:
        return self._domain

    def now(self) -> float:
        return time.monotonic() - self._t0


class FakeClock:
    """测试用：显式前进。"""

    def __init__(self, start: float = 0.0, domain: str = "test") -> None:
        self._t = float(start)
        self._domain = domain

    @property
    def domain(self) -> str:
        return self._domain

    def now(self) -> float:
        return self._t

    def advance(self, dt: float) -> float:
        if dt < 0:
            raise ValueError("时间不能倒流")
        self._t += float(dt)
        return self._t

    def set(self, t: float) -> float:
        if t < self._t:
            raise ValueError(f"FakeClock 不能回退：{t} < {self._t}")
        self._t = float(t)
        return self._t
