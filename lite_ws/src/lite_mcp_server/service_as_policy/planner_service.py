"""规划服务抽象：**异步请求、非阻塞取用**。

③ 的规划不在 MCP 进程里做，而是请求独立的 ``move_group``（MoveIt2），
通过 action 的 future 回调拿结果；30 Hz 的控制循环只调 :meth:`poll`，
**绝不等待网络/规划**。

真实实现见 :class:`service_as_policy.moveit_planner.MoveItPlanner`；
测试与无 MoveIt 环境用 :class:`ScriptedPlanner` / :class:`InProcessPlanner`
（后者包住进程内经典 RRT，仅供测试与联调）。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np


@dataclass(frozen=True)
class PlanResult:
    """一次规划请求的结果（成功时给 14 维关节 waypoints）。"""

    request_id: str
    ok: bool
    waypoints: np.ndarray | None = None
    duration_s: float | None = None
    reason: str = ""


@dataclass(frozen=True)
class PlannerAvailability:
    """规划后端"现在能不能真的受理请求"——不是"参数开了没有"。

    ``state``：
    * ``ready``        action server 已可发现，请求会被受理；
    * ``unavailable`` 明确不可用（没有 move_group 可执行 / 没有 /move_action）；
    * ``starting``     正在进行 bring-up，还没就绪（自动拉起后立刻的状态）；
    * ``unknown``      没法判断（后端没有实现可用性查询）。
    """

    backend: str = "none"
    state: str = "unknown"
    detail: str = ""
    checked_at: float | None = None

    @property
    def ready(self) -> bool:
        return self.state == "ready"

    def to_dict(self) -> dict[str, Any]:
        return {
            "backend": self.backend,
            "state": self.state,
            "ready": self.ready,
            "detail": self.detail,
            "checked_at": self.checked_at,
        }


class PlannerService(Protocol):
    """所有规划后端都实现这三个方法（``availability`` 是可选扩展）。"""

    def request(
        self,
        request_id: str,
        *,
        arm: str,
        goal_pose: np.ndarray,
        start_q: np.ndarray,
        group: str,
        frame_id: str,
    ) -> None: ...

    def cancel(self) -> None: ...

    def poll(self) -> PlanResult | None:
        """非阻塞：有结果就返回一次，没有就返回 ``None``。"""

    # 可选：``availability()`` —— 没有实现时调度侧按 ``unknown`` 处理。


@dataclass
class ScriptedPlanner:
    """测试用：按脚本依次返回结果；``pending`` 模拟"还在算"。"""

    results: list[PlanResult] = field(default_factory=list)
    requests: list[dict] = field(default_factory=list)
    cancelled: int = 0

    def request(self, request_id, *, arm, goal_pose, start_q, group, frame_id) -> None:
        self.requests.append(
            {
                "request_id": request_id,
                "arm": arm,
                "goal_pose": np.asarray(goal_pose, dtype=np.float64).copy(),
                "start_q": np.asarray(start_q, dtype=np.float64).copy(),
                "group": group,
                "frame_id": frame_id,
            }
        )

    def cancel(self) -> None:
        self.cancelled += 1

    def poll(self) -> PlanResult | None:
        return self.results.pop(0) if self.results else None

    def availability(self) -> PlannerAvailability:
        return PlannerAvailability(backend="scripted", state="ready", detail="test double")


@dataclass
class InProcessPlanner:
    """把进程内经典 RRT 包成同样的异步接口（测试；无 MoveIt 时可显式启用）。"""

    planner: object                      # ClassicRRTPlanner（避免循环 import）
    _pending: PlanResult | None = None
    requests: list[dict] = field(default_factory=list)

    def request(self, request_id, *, arm, goal_pose, start_q, group, frame_id) -> None:
        self.requests.append({"request_id": request_id, "arm": arm, "group": group})
        started = time.monotonic()
        path = self.planner.plan(np.asarray(start_q[:14], dtype=np.float64), goal_pose)
        if path is None:
            self._pending = PlanResult(
                request_id=request_id, ok=False, reason="进程内 RRT 未找到可行路径"
            )
            return
        self._pending = PlanResult(
            request_id=request_id,
            ok=True,
            waypoints=np.asarray(path, dtype=np.float64),
            duration_s=time.monotonic() - started,
        )

    def cancel(self) -> None:
        self._pending = None

    def poll(self) -> PlanResult | None:
        result, self._pending = self._pending, None
        return result

    def availability(self) -> PlannerAvailability:
        # 进程内规划器不需要任何外部 action server，天然可用
        return PlannerAvailability(backend="in-process", state="ready", detail="same process")


class UnavailablePlanner:
    """最小可用性替身：后端"存在但不可用"，用来测诚实化路径（无 ROS）。"""

    def __init__(self, detail: str = "move_group /move_action 不可用") -> None:
        self.backend = "stub"
        self.detail = detail
        self.requests: list[str] = []

    def request(self, request_id, *, arm, goal_pose, start_q, group, frame_id) -> None:
        self.requests.append(request_id)

    def cancel(self) -> None:
        return None

    def poll(self) -> PlanResult | None:
        return None

    def availability(self) -> PlannerAvailability:
        return PlannerAvailability(backend=self.backend, state="unavailable", detail=self.detail)
