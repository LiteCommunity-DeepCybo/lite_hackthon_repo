"""issue #21 的回归：规划后端不可用时，接口必须"说不出可用"。

覆盖四件事：
1. `capabilities` 里不出现 `pose_global`，`planning.state` 如实；
2. `move_pose_global` **同步**返回 ok=false（不是 ok=true + 异步错误）；
3. 后端在但算失败 → 仍然是异步语义，但 `planner.error_kind` 说清是 planning；
4. 接入计划的**那一拍**不再因 space 变化抛出 16/14 维不匹配。
"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.schema import ObservationSchema
from integrations.lite_move_controller import MoveControllerSink

from service_as_policy import tools
from service_as_policy.planner_service import (
    PlanResult,
    PlannerAvailability,
    ScriptedPlanner,
    UnavailablePlanner,
)
from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

pytestmark = pytest.mark.contract

GOAL = dict(x=0.31, y=0.0, z=0.20, qx=0.0, qy=0.0, qz=0.0, qw=1.0)


def make_runtime(planner, *, clock=None) -> tuple[AgentRuntime, FakeClock]:
    clock = clock or FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {a: PoseTarget(a, HOME_POSE[0], HOME_POSE[1]) for a in ("left", "right")},
        control_period=1 / 30,
        planner_service=planner,
        plan_groups={"left": "left_arm", "right": "right_arm"},
    )
    sent: list = []
    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=sent.append,
        publish_joints=sent.append,
        read_state=lambda: np.zeros(16),
        joint_mode="arms_grippers",
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock)
    runtime.session.arm(confirm=True)
    return runtime, clock


# --- 1. 能力声明 -----------------------------------------------------------
def test_capabilities_hides_pose_global_when_backend_is_down() -> None:
    runtime, _ = make_runtime(UnavailablePlanner())
    payload = tools.capabilities(runtime)
    assert payload["planning"]["state"] == "unavailable"
    assert payload["planning"]["backend"] == "stub"
    assert "MoveIt-planned global pose" not in " ".join(payload["interfaces"])
    assert runtime.session.available_interfaces == ("joint_linear", "pose_linear")


def test_capabilities_advertises_pose_global_when_ready() -> None:
    runtime, _ = make_runtime(ScriptedPlanner())  # 测试双自带 ready
    payload = tools.capabilities(runtime)
    assert payload["planning"]["state"] == "ready"
    assert "pose_global" in runtime.session.available_interfaces


# --- 2. 同步拒绝 -----------------------------------------------------------
def test_move_pose_global_fails_synchronously_when_backend_is_down() -> None:
    runtime, _ = make_runtime(UnavailablePlanner("move_group 未启动"))
    result = tools.move_pose_global(runtime, "right", **GOAL, speed_scale=0.3)
    assert result["ok"] is False
    assert "planner_unavailable" in result["reason"]
    assert "move_group" in result["reason"]
    assert result["planner"]["state"] == "unavailable"


def test_no_request_is_queued_when_the_backend_is_down() -> None:
    planner = UnavailablePlanner()
    runtime, _ = make_runtime(planner)
    tools.move_pose_global(runtime, "right", **GOAL)
    assert planner.requests == []  # 一个规划请求都不该发出去


def test_status_reports_the_planner_state_and_no_stale_error() -> None:
    runtime, _ = make_runtime(UnavailablePlanner())
    tools.move_pose_global(runtime, "right", **GOAL)
    status = tools.get_status(runtime)["status"]
    assert status["planner"]["state"] == "unavailable"
    assert status["planner"]["error_kind"] is None  # 没有"进行中"的失败可言
    assert status["planning"] is None


# --- 3. 真正的异步失败仍走 last_plan_error，但带 kind ----------------------
def test_planner_side_failure_is_classified_as_planning() -> None:
    planner = ScriptedPlanner(
        results=[PlanResult("plan-1", False, reason="move_group 规划失败（error_code=-1）")]
    )
    runtime, clock = make_runtime(planner)
    assert tools.move_pose_global(runtime, "right", **GOAL)["ok"] is True  # 受理
    clock.advance(1 / 30)
    runtime.tick()
    status = runtime.session.status()
    assert status["last_plan_error_kind"] == "planning"
    assert "error_code" in status["last_plan_error"]


def test_successful_adoption_clears_the_error_kind() -> None:
    waypoints = np.linspace(0.0, 0.2, 3)[:, None] * np.ones(14)[None, :]
    planner = ScriptedPlanner(results=[PlanResult("plan-1", True, waypoints=waypoints)])
    runtime, clock = make_runtime(planner)
    tools.move_pose_global(runtime, "right", **GOAL)
    clock.advance(1 / 30)
    runtime.tick()
    status = runtime.session.status()
    assert status["last_plan_error"] is None
    assert status["last_plan_error_kind"] is None


# --- 4. 接入那一拍不再抛错 -------------------------------------------------
def test_space_switch_tick_is_skipped_instead_of_raising() -> None:
    waypoints = np.linspace(0.0, 0.2, 3)[:, None] * np.ones(14)[None, :]
    planner = ScriptedPlanner(results=[PlanResult("plan-1", True, waypoints=waypoints)])
    runtime, clock = make_runtime(planner)
    assert runtime.session.mode == "pose"  # 位姿源在跑
    tools.move_pose_global(runtime, "right", **GOAL)

    # 这一拍：位姿源 poll → poll_plan 接入关节轨迹 → space 变化
    clock.advance(1 / 30)
    result = runtime.tick()  # 以前这里抛 ValueError（16 维 vs 14 维 schema）
    assert result.applied is None
    assert runtime.session.space_switch_skips == 1

    # 下一拍仲裁器换到关节源，正常下发
    clock.advance(1 / 30)
    tick = runtime.tick()
    assert tick.requested is not None and tick.requested.values.shape == (16,)
    assert runtime.session.space_switch_skips == 1


def test_tick_errors_counter_is_exposed_in_status() -> None:
    runtime, _ = make_runtime(ScriptedPlanner())
    runtime.session.tick_errors += 3
    assert tools.get_status(runtime)["status"]["counters"]["tick_errors"] == 3


def test_unknown_backend_is_not_treated_as_ready() -> None:
    class NoProbe:
        def request(self, *a, **k):
            return None

        def cancel(self):
            return None

        def poll(self):
            return None

    runtime, _ = make_runtime(NoProbe())
    assert runtime.session.planner_availability().state == "unknown"
    result = tools.move_pose_global(runtime, "right", **GOAL)
    assert result["ok"] is False and "planner_unavailable" in result["reason"]


def test_availability_probe_failure_degrades_to_unknown() -> None:
    class BadProbe(ScriptedPlanner):
        def availability(self):
            raise RuntimeError("graph gone")

    runtime, _ = make_runtime(BadProbe())
    availability = runtime.session.planner_availability()
    assert availability.state == "unknown"
    assert "graph gone" in availability.detail


def test_planner_availability_is_json_safe() -> None:
    import json

    payload = PlannerAvailability(backend="moveit", state="ready").to_dict()
    json.dumps(payload)


# --- 2026-12-02（真机复现后新增）-------------------------------------------
def test_process_liveness_overrides_a_lying_graph() -> None:
    """动作图在服务端死后还能报 ready 20 s+（实测）；进程视角必须能立刻戳穿。"""
    planner = ScriptedPlanner()          # 自带 availability()=ready
    runtime, _ = make_runtime(planner)
    assert runtime.session.planner_ready is True

    runtime.session.set_planner_probes(
        liveness=lambda: {"managed": True, "running": False, "detail": "move_group 进程已不在"}
    )
    availability = runtime.session.planner_availability()
    assert availability.state == "crashed"
    assert "进程已不在" in availability.detail
    assert "pose_global" not in runtime.session.available_interfaces
    result = tools.move_pose_global(runtime, "right", **GOAL)
    assert result["ok"] is False and "planner_unavailable" in result["reason"]


def test_unmanaged_backend_still_trusts_the_graph() -> None:
    """external（别人拉起的）时 managed=False，不能误判成不可用。"""
    runtime, _ = make_runtime(ScriptedPlanner())
    runtime.session.set_planner_probes(
        liveness=lambda: {"managed": False, "running": False, "detail": ""}
    )
    assert runtime.session.planner_ready is True


def test_status_exposes_supervisor_block() -> None:
    runtime, _ = make_runtime(ScriptedPlanner())
    runtime.session.set_planner_probes(
        liveness=lambda: {"managed": True, "running": True, "detail": ""},
        supervisor=lambda: {"state": "ready", "pid": 42, "pgid": 42, "restarts": 0},
    )
    status = runtime.session.status()
    assert status["planner"]["supervisor"]["pid"] == 42


def test_goal_acceptance_timeout_fails_fast() -> None:
    """goal 发出去没人受理 → 1 s 内失败，而不是等 plan_timeout_s=10 报"规划超时"。"""
    import time as _time

    from service_as_policy.moveit_planner import MoveItPlanner

    planner = object.__new__(MoveItPlanner)   # 不跑 __init__（它要 rclpy/moveit_msgs）
    planner._lock = __import__("threading").Lock()
    planner._results = __import__("collections").deque(maxlen=8)
    planner._request_id = "plan-1"
    planner._goal_handle = None
    planner._goal_accept_timeout_s = 0.2
    planner._goal_sent_at = _time.monotonic() - 1.0   # 1 s 前发的，一直没人受理
    planner.failures = 0
    planner.last_error = ""

    result = planner.poll()
    assert result is not None and result.ok is False
    assert "受理" in result.reason
    assert planner.failures == 1
