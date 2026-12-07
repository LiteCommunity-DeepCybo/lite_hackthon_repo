"""ActionSource 契约：位姿源/关节源必须满足抽象层的全部断言。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import SourceConformance

from service_as_policy.session import MotionSession
from service_as_policy.sources import AgentJointSource, AgentPoseSource
from service_as_policy.types import JointTarget, PoseTarget

from .conftest import HOME_POSE

pytestmark = pytest.mark.contract


def armed_session() -> tuple[MotionSession, FakeClock]:
    clock = FakeClock(domain="control")

    def read_pose():
        return {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")}

    session = MotionSession(clock=clock, read_state=lambda: np.zeros(16), read_pose=read_pose)
    session.arm(confirm=True)
    session.move_pose_linear(
        PoseTarget("left", (0.31, 0.0, 0.20), HOME_POSE[1]), speed_scale=0.2
    )
    return session, clock


class TestAgentPoseSourceContract(SourceConformance):
    def make_source(self):
        session, clock = armed_session()
        return AgentPoseSource(session, clock), clock


def test_pose_source_emits_armed_target() -> None:
    session, clock = armed_session()
    source = AgentPoseSource(session, clock)
    packet = source.poll(None, clock.now())
    assert packet is not None
    assert packet.source.kind == "agent"
    assert packet.values.shape == (14,)
    assert packet.meta["gripper"] == {"left": 0.0, "right": 0.0}


def test_pose_source_is_silent_before_arming() -> None:
    session, clock = armed_session()
    session.disarm()
    assert AgentPoseSource(session, clock).poll(None, clock.now()) is None


def test_pose_source_repeats_target_after_reaching() -> None:
    """到位之后仍要按 30 Hz 重发（否则下游 60 ms 超时会进 DWELL）。"""
    session, clock = armed_session()
    source = AgentPoseSource(session, clock)
    samples = []
    for _ in range(400):
        packet = source.poll(None, clock.now())
        assert packet is not None
        samples.append(packet.values.copy())
        clock.advance(1 / 30)
    # 到位后继续按 30 Hz 重发同一目标（下游才不会 60 ms 超时）
    np.testing.assert_allclose(samples[-1], samples[-2], atol=1e-12)


def test_pose_source_is_silent_in_joint_mode() -> None:
    session, clock = armed_session()
    session.move_joints_linear(JointTarget(tuple([0.0] * 14 + [0.0, 0.0])))
    assert AgentPoseSource(session, clock).poll(None, clock.now()) is None


def test_joint_source_emits_16_dim_and_gripper() -> None:
    clock = FakeClock(domain="control")
    holder: list = [None]

    def read_state() -> np.ndarray:
        """假夹爪跟着指令走；否则卡死判据会（正确地）中止斜坡。"""
        state = np.zeros(16)
        session = holder[0]
        if session is not None:
            state[14] = session.grippers.commanded("left")
        return state

    session = MotionSession(
        clock=clock,
        read_state=read_state,
        read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
    )
    holder[0] = session
    session.arm(confirm=True)
    session.set_gripper("left", 0.03)
    session.move_joints_linear(JointTarget(tuple([0.02] * 14 + [0.03, 0.0])))
    source = AgentJointSource(session, clock)
    # 夹爪走限速斜坡：第一拍锚定实测（0），之后逐拍逼近目标
    values = []
    for _ in range(20):
        clock.advance(1 / 30)
        packet = source.poll(None, clock.now())
        assert packet is not None
        assert packet.values.shape == (16,)
        values.append(float(packet.values[14]))
    assert values[0] == pytest.approx(0.0)
    assert values[-1] > 0.0
    assert all(b >= a - 1e-12 for a, b in zip(values, values[1:]))


class TestAgentJointSourceContract(SourceConformance):
    def make_source(self):
        clock = FakeClock(domain="control")
        session = MotionSession(
            clock=clock,
            read_state=lambda: np.zeros(16),
            read_pose=lambda: {arm: PoseTarget(arm, HOME_POSE[0], HOME_POSE[1]) for arm in ("left", "right")},
        )
        session.arm(confirm=True)
        session.move_joints_linear(JointTarget(tuple([0.02] * 14 + [0.0, 0.0])), speed_scale=0.2)
        return AgentJointSource(session, clock), clock
