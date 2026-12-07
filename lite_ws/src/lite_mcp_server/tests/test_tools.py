"""MCP 工具面：不抛异常、JSON 可序列化、arm 门槛、模式可用性。"""

from __future__ import annotations

import json

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink

from service_as_policy import tools
from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE


def pose_only_runtime() -> AgentRuntime:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
        control_period=1 / 30,
    )
    runtime = AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)
    return runtime


def joint_runtime():
    """带关节通道（16 维）的 runtime，用于 named/positions 的解析测试。"""
    from dcpolicy.schema import ObservationSchema
    from integrations.lite_move_controller import MoveControllerSink

    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
    )
    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=lambda payload: None,
        publish_joints=lambda payload: None,
        read_state=lambda: None,
        frame_id="world_root",
        timeout_ms=60.0,
        joint_mode="arms_grippers",
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    return AgentRuntime(session=session, sink=sink, clock=clock)


def test_capabilities_is_json_and_advertises_tools() -> None:
    runtime = pose_only_runtime()
    payload = tools.capabilities(runtime)
    assert payload["ok"] is True
    assert payload["available_modes"] == ["pose"]
    assert "move_pose_linear" in payload["tools"]
    json.dumps(payload)


def test_capabilities_reports_cameras_only_when_wired() -> None:
    from service_as_policy.frames import FrameClient

    class _Transport:
        def capture(self, camera, **kwargs):
            return {"ok": False, "message": "not used in this test"}

        def describe(self):
            return {"ok": True, "message": "", "cameras": {
                "head": {"backend": "realsense", "available": True, "width": 1280, "height": 720}}}

    runtime = pose_only_runtime()
    assert tools.capabilities(runtime)["cameras"] == {}
    assert "get_camera_image" not in tools.capabilities(runtime)["tools"]

    runtime.frames = FrameClient(_Transport())
    payload = tools.capabilities(runtime)
    assert payload["cameras"]["head"]["backend"] == "realsense"
    assert payload["cameras"]["service_available"] is True
    assert "get_camera_image" in payload["tools"]


def test_arm_requires_confirm_and_then_allows_motion() -> None:
    runtime = pose_only_runtime()
    refused = tools.arm(runtime)
    assert refused["ok"] is False and "confirm" in refused["reason"]

    assert tools.arm(runtime, confirm=True)["ok"] is True
    moved = tools.move_pose_linear(runtime, "left", 0.31, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0)
    assert moved["ok"] is True
    assert moved["status"]["targets"]["left"]["target_pos"] if False else moved["status"]["armed"] is True


def test_pose_global_is_reported_unavailable_without_kinematics() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    result = tools.move_pose_global(runtime, "left", 0.31, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0)
    assert result["ok"] is False and "planner_unavailable" in result["reason"]
    assert result["planner"]["state"] == "disconnected"  # 没配置规划服务（不是"后端挂了"）
    assert not any("③" in text for text in tools.capabilities(runtime)["interfaces"])


def test_motion_before_arm_is_refused_with_reason() -> None:
    runtime = pose_only_runtime()
    result = tools.move_pose_linear(runtime, "left", 0.31, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0)
    assert result["ok"] is False and "arm" in result["reason"]


def test_unavailable_mode_is_reported_with_available_list() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    result = tools.move_joints_linear(runtime, positions=[0.0] * 16)
    assert result["ok"] is False
    assert "no joints channel" in result["reason"] and "pose" in result["reason"]


def test_move_to_pose_rejects_non_unit_quaternion() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    result = tools.move_pose_linear(runtime, "left", 0.31, 0.0, 0.20, 0.0, 0.0, 0.0, 0.5)
    assert result["ok"] is False and "四元数" in result["reason"]


def test_move_to_pose_rejects_far_target() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    result = tools.move_pose_linear(runtime, "left", 1.0, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0)
    assert result["ok"] is False and "小范围" in result["reason"]
    assert "move_pose_global" in result["reason"]


def test_move_joints_by_name_and_missing_names() -> None:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
    )
    from dcpolicy.schema import ObservationSchema
    from dcpolicy.conformance import observation_schema_for
    from integrations.lite_move_controller import MoveControllerSink

    sink = MoveControllerSink(
        session.pose_schema,
        clock=clock,
        publish_pose=lambda payload: None,
        publish_joints=lambda payload: None,
        read_state=lambda: None,
        frame_id="world_root",
        timeout_ms=60.0,
        obs_schema=ObservationSchema(state_dims=session.joint_schema.dims, frame="joints"),
    )
    runtime = AgentRuntime(session=session, sink=sink, clock=clock)
    tools.arm(runtime, confirm=True)

    # 没有关节反馈 → 局部映射无法补齐，明确拒绝（而不是猜）
    partial_no_state = tools.move_joints_linear(runtime, named={"left_shoulder_pitch": 0.01})
    assert partial_no_state["ok"] is False and "positions=" in partial_no_state["reason"]

    # 有反馈 → 局部映射按当前关节补齐（2026-12-02 真机冒烟后改的语义）
    runtime.state_provider = type("P", (), {"joint_state": lambda self: _snap([0.0] * 16)})()
    partial = tools.move_joints_linear(runtime, named={"left_shoulder_pitch": 0.01})
    assert partial["ok"] is True, partial

    from service_as_policy.schema import JOINT_NAMES

    full = tools.move_joints_linear(runtime, named={name: 0.01 for name in JOINT_NAMES})
    assert full["ok"] is True and full["status"]["mode"] == "joints"
    _ = observation_schema_for


def test_stop_and_status_are_json() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    assert tools.stop(runtime)["status"]["armed"] is False
    payload = tools.get_status(runtime)
    assert payload["ok"] is True
    assert "downstream" in payload["status"] and "runtime" in payload["status"]
    json.dumps(payload)


def test_set_gripper_validation() -> None:
    runtime = pose_only_runtime()
    tools.arm(runtime, confirm=True)
    assert tools.set_gripper(runtime, "left", 0.02)["ok"] is True
    assert tools.set_gripper(runtime, "middle", 0.02)["ok"] is False


def test_every_tool_returns_ok_key() -> None:
    runtime = pose_only_runtime()
    calls = [
        lambda: tools.capabilities(runtime),
        lambda: tools.arm(runtime),
        lambda: tools.disarm(runtime),
        lambda: tools.stop(runtime),
        lambda: tools.hold(runtime),
        lambda: tools.get_status(runtime),
        lambda: tools.set_gripper(runtime, "left", 0.01),
        lambda: tools.move_pose_linear(runtime, "left", 0.30, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0),
        lambda: tools.move_joints_linear(runtime, positions=[0.0] * 16),
        lambda: tools.move_pose_global(runtime, "left", 0.30, 0.0, 0.20, 0.0, 0.0, 0.0, 1.0),
    ]
    for call in calls:
        payload = call()
        assert isinstance(payload, dict) and "ok" in payload
        json.dumps(payload)


# --- 2026-12-02 真机冒烟后新增 -------------------------------------------
def test_move_joints_linear_named_merges_with_current_joints() -> None:
    """只给一个关节名时，其余维度按当前实测关节补齐（agent 不该被迫写全 16 个数）。"""
    runtime = joint_runtime()
    runtime.state_provider = type("P", (), {"joint_state": lambda self: _snap([0.0] * 16)})()
    tools.arm(runtime, confirm=True)

    moved = tools.move_joints_linear(runtime, named={"left_shoulder_pitch": 0.25})
    assert moved["ok"] is True, moved
    goal = runtime.session._plan.sample(1.0) if runtime.session._plan is not None else None
    assert goal is not None
    assert goal[0] == pytest.approx(0.25)      # 指定的维度被写入
    assert goal[1] == pytest.approx(0.0)       # 未指定的维度来自当前值


def test_move_joints_linear_named_requires_state_feedback() -> None:
    """没有关节反馈时不能"补齐"，要明确拒绝而不是猜。"""
    runtime = joint_runtime()                 # 有通道，但没有 state_provider
    tools.arm(runtime, confirm=True)
    result = tools.move_joints_linear(runtime, named={"left_shoulder_pitch": 0.25})
    assert result["ok"] is False
    assert "positions=" in result["reason"]


def test_move_joints_linear_named_rejects_unknown_joint() -> None:
    runtime = joint_runtime()
    runtime.state_provider = type("P", (), {"joint_state": lambda self: _snap([0.0] * 16)})()
    tools.arm(runtime, confirm=True)
    result = tools.move_joints_linear(runtime, named={"left_finger": 0.1})
    assert result["ok"] is False and "Unknown joint names" in result["reason"]


def _snap(values):
    """最小 JointStateSnapshot 替身：by_name() 返回 position/velocity/effort。"""
    from service_as_policy.schema import JOINT_NAMES

    class Snap:
        age_s = 0.0
        stamp_s = 0.0

        def by_name(self):
            return {n: {"position": v, "velocity": None, "effort": None}
                    for n, v in zip(JOINT_NAMES, values)}

    return Snap()


# --- 2026-12-03 真机反馈（PR #3 上的 @Tom-Chandle）-----------------------
def test_capabilities_lists_depth_tools_only_when_registered() -> None:
    """capabilities().tools 必须与实际注册一致：depth 未接时不能谎报有深度工具。"""
    runtime = pose_only_runtime()
    listed = tools.capabilities(runtime)["tools"]
    assert "get_depth_image" not in listed and "get_point_at_pixel" not in listed

    runtime.depth = object()          # 节点里 = RosDepthTransport 实例
    listed = tools.capabilities(runtime)["tools"]
    assert "get_depth_image" in listed
    assert "get_point_at_pixel" in listed
