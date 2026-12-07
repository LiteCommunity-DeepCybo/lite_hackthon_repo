"""规划服务的异步语义：请求 → 规划中 → 结果落地/失败/超时/取消/过期丢弃。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock

from service_as_policy.errors import CommandRejected
from service_as_policy.planner_service import PlanResult, ScriptedPlanner
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

DT = 1 / 30


def waypoints(rows: int = 3) -> np.ndarray:
    """14 维肘部路径：q1 先抬再落（用于观察三次多项式起速为 0）。"""
    path = np.zeros((rows, 14))
    if rows >= 3:
        path[1, 1] = 0.5
        path[-1, 0] = 0.3
        path[-1, 1] = 0.3
    else:
        path[-1, 0] = 0.3
    return path


def make_env(planner: ScriptedPlanner, **kwargs) -> tuple[MotionSession, FakeClock]:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {a: PoseTarget(a, HOME_POSE[0], HOME_POSE[1]) for a in ("left", "right")},
        control_period=DT,
        planner_service=planner,
        **kwargs,
    )
    session.arm(confirm=True)
    return session, clock


def test_request_is_async_and_result_lands_on_poll() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner)
    status = session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    assert status["planning"]["request_id"] == "plan-1"
    assert status["plan"] is None
    assert planner.requests[0]["arm"] == "left"
    assert planner.requests[0]["group"] == "left_arm"
    assert planner.requests[0]["frame_id"] == "world_root"

    planner.results.append(PlanResult("plan-1", True, waypoints=waypoints()))
    assert session.poll_plan(clock.now()) is not None
    assert session.status()["plan"]["kind"] == "joint_cubic_path"


def test_streaming_waits_until_plan_arrives() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    # 规划期间冻结（不推进旧轨迹、也不发新目标）
    assert session.step_joints(clock.now()) is None
    planner.results.append(PlanResult("plan-1", True, waypoints=waypoints()))
    assert session.poll_plan(clock.now()) is not None
    assert session.step_joints(clock.now()) is not None


def test_failed_plan_is_reported_and_does_not_move() -> None:
    planner = ScriptedPlanner(results=[PlanResult("plan-1", False, reason="move_group 规划失败")])
    session, clock = make_env(planner)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    result = session.poll_plan(clock.now())
    assert result is not None and not result.ok
    status = session.status()
    assert status["plan"] is None
    assert status["last_plan_error"] == "move_group 规划失败"
    assert status["counters"]["plan_failures"] == 1
    assert session.step_joints(clock.now()) is None


def test_plan_timeout_cancels_and_reports() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner, plan_timeout_s=0.5)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    clock.advance(0.6)
    assert session.poll_plan(clock.now()) is None
    status = session.status()
    assert status["planning"] is None
    assert "超时" in status["last_plan_error"]
    assert planner.cancelled >= 1


def test_new_command_cancels_pending_plan() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.20), HOME_POSE[1]))
    assert planner.cancelled >= 1
    assert session.status()["planning"] is None


def test_stale_result_is_discarded() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    session.move_pose_global(PoseTarget("left", (0.30, 0.05, 0.0), (0.0, 0.0, 0.0, 1.0)))
    # 旧请求的结果晚到：必须丢弃，不能落到新请求上
    planner.results.append(PlanResult("plan-1", True, waypoints=waypoints()))
    session.poll_plan(clock.now())
    status = session.status()
    assert status["plan"] is None
    assert status["planning"]["request_id"] == "plan-2"


def test_stop_cancels_pending_plan() -> None:
    planner = ScriptedPlanner()
    session, clock = make_env(planner)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    session.stop()
    assert planner.cancelled >= 1
    assert session.status()["planning"] is None


def test_plan_cannot_exceed_duration_cap() -> None:
    planner = ScriptedPlanner(results=[PlanResult("plan-1", True, waypoints=waypoints(60))])
    session, clock = make_env(planner, max_duration_s=0.05)
    session.move_pose_global(PoseTarget("left", (0.35, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    session.poll_plan(clock.now())
    status = session.status()
    assert status["plan"] is None
    assert "超过上限" in (status["last_plan_error"] or "")
