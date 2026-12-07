"""State tools: joint/EE/gripper snapshots, staleness and the twist estimator."""

from __future__ import annotations

import math

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink

from service_as_policy import tools
from service_as_policy.runtime import AgentRuntime
from service_as_policy.session import MotionSession
from service_as_policy.state import (
    EeStateSnapshot,
    JointStateSnapshot,
    gripper_report,
    twist_from_poses,
)
from service_as_policy.types import PoseTarget

from .conftest import HOME_POSE

IDENTITY = (0.0, 0.0, 0.0, 1.0)


class FakeStateProvider:
    def __init__(self) -> None:
        self.joints = JointStateSnapshot(
            names=("left_shoulder_pitch", "left_gripper", "right_gripper"),
            positions=(0.1, 0.02, 0.047),
            velocities=(0.5, 0.0, 0.0),
            efforts=(1.5, None, None),
            stamp_s=12.0,
            age_s=0.02,
        )
        self.ee = (
            EeStateSnapshot(
                arm="left",
                position=(0.3, 0.0, 0.2),
                orientation=IDENTITY,
                frame="world_root",
                linear_velocity=(0.01, 0.0, 0.0),
                angular_velocity=(0.0, 0.0, 0.1),
                age_s=0.03,
            ),
            EeStateSnapshot(arm="right", position=(0.3, 0.1, 0.2), orientation=IDENTITY, frame="world_root"),
        )

    def joint_state(self):
        return self.joints

    def ee_state(self):
        return self.ee


def make_runtime(*, provider=None) -> AgentRuntime:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {a: PoseTarget(a, HOME_POSE[0], HOME_POSE[1]) for a in ("left", "right")},
    )
    return AgentRuntime(
        session=session,
        sink=FakeSink(session.pose_schema, clock=clock),
        clock=clock,
        state_provider=provider,
    )


# --- twist math -------------------------------------------------------------
def test_twist_linear_and_angular() -> None:
    v, w = twist_from_poses((0, 0, 0), IDENTITY, 0.0, (0.033, 0, 0), IDENTITY, 0.033)
    np.testing.assert_allclose(v, [1.0, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(w, [0.0, 0.0, 0.0], atol=1e-9)

    theta = math.radians(10.0)
    q1 = (0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2))
    v2, w2 = twist_from_poses((0, 0, 0), IDENTITY, 0.0, (0, 0, 0), q1, 0.033)
    np.testing.assert_allclose(v2, [0.0, 0.0, 0.0], atol=1e-9)
    assert w2[2] == pytest.approx(theta / 0.033, rel=1e-6)


def test_twist_takes_shortest_arc() -> None:
    # 350° 旋转等价于 -10°：角速度方向应为 -z，而不是 +z 的大角度
    theta = math.radians(350.0)
    q1 = (0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2))
    _, w = twist_from_poses((0, 0, 0), IDENTITY, 0.0, (0, 0, 0), q1, 0.033)
    assert w[2] < 0


def test_twist_returns_none_for_degenerate_dt() -> None:
    assert twist_from_poses((0, 0, 0), IDENTITY, 1.0, (0, 0, 0), IDENTITY, 1.0) is None


# --- gripper ----------------------------------------------------------------
def test_gripper_report_metres_and_fraction() -> None:
    snapshot = JointStateSnapshot(names=("left_gripper", "right_gripper"), positions=(0.0235, 0.047))
    report = gripper_report(snapshot)
    assert report["left"]["opening_m"] == pytest.approx(0.0235)
    assert report["left"]["opening_fraction"] == pytest.approx(0.5)
    assert report["right"]["opening_fraction"] == pytest.approx(1.0)


def test_gripper_report_handles_missing_joints() -> None:
    report = gripper_report(JointStateSnapshot(names=("left_shoulder_pitch",), positions=(0.1,)))
    assert report["left"] == {"opening_m": None, "opening_fraction": None}


# --- tools ------------------------------------------------------------------
def test_state_tools_require_a_provider() -> None:
    runtime = make_runtime(provider=None)
    for call in (
        lambda: tools.get_joint_state(runtime),
        lambda: tools.get_ee_state(runtime),
        lambda: tools.get_gripper_state(runtime),
    ):
        payload = call()
        assert payload["ok"] is False and "state provider" in payload["reason"]


def test_get_joint_state_units_and_filter() -> None:
    runtime = make_runtime(provider=FakeStateProvider())
    payload = tools.get_joint_state(runtime)
    assert payload["ok"] is True
    assert payload["joints"]["left_shoulder_pitch"]["position"] == pytest.approx(0.1)
    assert payload["joints"]["left_gripper"]["position"] == pytest.approx(0.02)
    assert payload["age_s"] == pytest.approx(0.02)
    assert "revolute" in payload["units"]

    filtered = tools.get_joint_state(runtime, joints=["left_gripper"])
    assert list(filtered["joints"]) == ["left_gripper"]
    bad = tools.get_joint_state(runtime, joints=["nope"])
    assert bad["ok"] is False and "Unknown joint names" in bad["reason"]


def test_get_ee_state_all_and_filtered() -> None:
    runtime = make_runtime(provider=FakeStateProvider())
    payload = tools.get_ee_state(runtime)
    assert set(payload["arms"]) == {"left", "right"}
    left = payload["arms"]["left"]
    assert left["position"] == pytest.approx([0.3, 0.0, 0.2])
    assert left["linear_velocity"][0] == pytest.approx(0.01)
    assert left["velocity_estimated"] is True
    assert payload["arms"]["right"]["linear_velocity"] is None

    only = tools.get_ee_state(runtime, arm="right")
    assert list(only["arms"]) == ["right"]
    bad = tools.get_ee_state(runtime, arm="middle")
    assert bad["ok"] is False


def test_get_ee_state_without_tf() -> None:
    provider = FakeStateProvider()
    provider.ee = ()
    runtime = make_runtime(provider=provider)
    payload = tools.get_ee_state(runtime)
    assert payload["ok"] is False and "TF" in payload["reason"]


def test_get_gripper_state() -> None:
    runtime = make_runtime(provider=FakeStateProvider())
    payload = tools.get_gripper_state(runtime)
    assert payload["ok"] is True
    assert payload["grippers"]["left"]["opening_m"] == pytest.approx(0.02)
    assert payload["grippers"]["right"]["opening_fraction"] == pytest.approx(1.0)


def test_capabilities_lists_state_tools() -> None:
    runtime = make_runtime(provider=FakeStateProvider())
    payload = tools.capabilities(runtime)
    for name in ("get_joint_state", "get_ee_state", "get_gripper_state", "get_status"):
        assert name in payload["tools"]
    assert "age_s" in payload["state"]
