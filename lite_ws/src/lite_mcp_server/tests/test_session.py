"""目标状态机：三条接口的入口语义、arm 门槛、过期、停止、状态。"""

from __future__ import annotations

import json

import numpy as np
import pytest

from dcpolicy.clock import FakeClock

from service_as_policy.errors import CommandRejected
from service_as_policy.session import MotionSession
from service_as_policy.types import JointTarget, PoseTarget

from .conftest import HOME_POSE, make_read_pose

DT = 1 / 30


def make_session(**kwargs) -> tuple[MotionSession, FakeClock]:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=make_read_pose(),
        control_period=DT,
        **kwargs,
    )
    return session, clock


def test_arm_requires_explicit_confirmation() -> None:
    session, _ = make_session()
    with pytest.raises(CommandRejected, match="confirm"):
        session.arm(confirm=False)
    assert session.arm(confirm=True)["armed"] is True


def test_arm_requires_feedback_channels() -> None:
    clock = FakeClock()
    session = MotionSession(clock=clock)
    with pytest.raises(CommandRejected, match="反馈通道"):
        session.arm(confirm=True)


def test_commands_are_rejected_before_arming() -> None:
    session, _ = make_session()
    with pytest.raises(CommandRejected, match="arm"):
        session.move_pose_linear(PoseTarget("left", HOME_POSE[0], HOME_POSE[1]))
    with pytest.raises(CommandRejected, match="arm"):
        session.move_joints_linear(JointTarget(tuple([0.0] * 16)))


def test_available_interfaces_reflect_planner() -> None:
    session, _ = make_session()
    assert session.available_interfaces == ("joint_linear", "pose_linear")


# --- ① 关节直通 -------------------------------------------------------------
def test_joint_linear_interpolates_from_current_over_duration() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    goal = tuple([0.4] * 14 + [0.0, 0.0])
    session.move_joints_linear(JointTarget(goal))
    status = session.status()
    assert status["plan"]["kind"] == "joint_linear"
    assert status["mode"] == "joints"
    duration = status["plan"]["duration_s"]
    assert duration == pytest.approx(0.4 / 0.5)  # 0.4 rad / 0.5 rad/s

    first = session.step_joints(clock.now())
    assert first is not None and np.allclose(first[:14], 0.0)
    clock.advance(duration / 2)
    mid = session.step_joints(clock.now())
    assert mid is not None and np.allclose(mid[:14], 0.2, atol=1e-9)
    clock.advance(duration)
    assert np.allclose(session.step_joints(clock.now())[:14], 0.4, atol=1e-9)


class GripperFollower:
    """假的"夹爪跟着指令走"的关节反馈：用来验证斜坡而不触发接触判据。"""

    def __init__(self, session_holder: list) -> None:
        self._holder = session_holder
        self.position = np.zeros(16)

    def __call__(self) -> np.ndarray:
        session = self._holder[0]
        if session is not None:
            for i, name in enumerate(("left_gripper", "right_gripper")):
                self.position[14 + i] = session.grippers.commanded(name.removesuffix("_gripper"))
        return self.position.copy()


def test_joint_linear_carries_gripper_command() -> None:
    """夹爪不再阶跃：目标先下发，实际值由 30 Hz 限速斜坡逐拍逼近。"""
    holder: list = [None]
    follower = GripperFollower(holder)
    session = MotionSession(
        clock=FakeClock(domain="control"),
        read_state=follower,
        read_pose=make_read_pose(),
        control_period=DT,
    )
    holder[0] = session
    clock = session.clock
    session.arm(confirm=True)
    session.set_gripper("left", 0.03)
    state = session.status()["grippers"]["left"]
    assert state["phase"] == "moving"
    assert state["target_m"] == pytest.approx(0.03)
    assert state["commanded_m"] == pytest.approx(0.0)  # 还没有任何一拍
    session.move_joints_linear(JointTarget(tuple([0.0] * 14 + [0.0, 0.0])))
    values = []
    for _ in range(600):
        clock.advance(DT)
        sample = session.step_joints(clock.now())
        if sample is not None:
            values.append(float(sample[14]))
    assert values, "斜坡期间必须有样本"
    # 单调不回头，且最终到位
    assert all(b >= a - 1e-9 for a, b in zip(values, values[1:]))
    assert values[-1] == pytest.approx(0.03, abs=1e-5)
    # 全程受速度上限约束：单拍位移不超过 max_speed*DT（外加一点数值余量）
    limit = session.gripper_limits.max_speed_m_s * DT + 1e-6
    steps = [b - a for a, b in zip(values, values[1:])]
    assert max(steps) <= limit
    assert session.status()["grippers"]["left"]["phase"] == "done"


def test_mode_switches_between_interfaces() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.move_joints_linear(JointTarget(tuple([0.1] * 14 + [0.0, 0.0])))
    assert session.step_pose(clock.now()) is None
    assert session.step_joints(clock.now()) is not None

    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.2), HOME_POSE[1]))
    assert session.step_joints(clock.now()) is None
    assert session.step_pose(clock.now()) is not None


# --- ② 位姿直通 -------------------------------------------------------------
def test_pose_linear_interpolates_position_and_keeps_other_arm() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.32, 0.0, 0.20), HOME_POSE[1]))
    status = session.status()
    assert status["plan"]["kind"] == "pose_linear"
    duration = status["plan"]["duration_s"]
    clock.advance(duration)
    value = session.step_pose(clock.now())
    assert value is not None
    assert value[0] == pytest.approx(0.32, abs=1e-9)      # 左臂到位
    assert value[7] == pytest.approx(0.30, abs=1e-9)      # 右臂保持


def test_pose_linear_rejects_large_move_and_points_to_global() -> None:
    session, _ = make_session()
    session.arm(confirm=True)
    with pytest.raises(CommandRejected, match="move_pose_global"):
        session.move_pose_linear(PoseTarget("left", (1.0, 0.0, 0.2), HOME_POSE[1]))


def test_pose_target_expires_and_freezes() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.move_pose_linear(
        PoseTarget("left", (0.32, 0.0, 0.20), HOME_POSE[1]), expires_s=0.05
    )
    session.step_pose(clock.now())
    clock.advance(0.2)
    frozen = session.step_pose(clock.now())
    assert frozen is not None
    assert session.status()["counters"]["expired"] >= 1
    # 过期后不再推进
    clock.advance(0.2)
    np.testing.assert_allclose(session.step_pose(clock.now()), frozen)


def test_stop_disarms_and_stops_streaming() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.2), HOME_POSE[1]))
    session.stop()
    assert session.step_pose(clock.now()) is None
    assert session.status()["armed"] is False


def test_hold_freezes_current_output() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.34, 0.0, 0.2), HOME_POSE[1]))
    clock.advance(0.5)
    before = session.step_pose(clock.now())
    session.hold()
    clock.advance(1.0)
    after = session.step_pose(clock.now())
    assert after is not None and before is not None
    np.testing.assert_allclose(before, after)


def test_duration_cap_is_enforced() -> None:
    session, _ = make_session(max_duration_s=0.1)
    session.arm(confirm=True)
    with pytest.raises(CommandRejected, match="超过上限"):
        session.move_pose_linear(PoseTarget("left", (0.32, 0.0, 0.2), HOME_POSE[1]))


def test_missing_pose_feedback_blocks_pose_motion() -> None:
    session, _ = make_session()
    session.arm(confirm=True)
    session.read_pose = lambda: None
    with pytest.raises(CommandRejected, match="位姿反馈"):
        session.move_pose_linear(PoseTarget("left", HOME_POSE[0], HOME_POSE[1]))


def test_status_is_json_serializable() -> None:
    session, _ = make_session()
    session.arm(confirm=True)
    session.move_pose_linear(PoseTarget("left", (0.31, 0.0, 0.2), HOME_POSE[1]))
    payload = session.status()
    json.dumps(payload)
    assert payload["plan"]["progress"] == 0.0


def test_gripper_validation() -> None:
    session, _ = make_session()
    session.arm(confirm=True)
    with pytest.raises(CommandRejected):
        session.set_gripper("middle", 0.0)
    with pytest.raises(CommandRejected):
        session.set_gripper("left", -0.01)
    with pytest.raises(CommandRejected, match="travel limit"):
        session.set_gripper("left", 0.2)  # 超过 0.047 m 行程
    with pytest.raises(CommandRejected):
        session.set_gripper("left", 0.01, mode="bogus")


def test_open_and_close_are_guarded_modes() -> None:
    session, clock = make_session()
    session.arm(confirm=True)
    session.open_gripper("left")
    assert session.status()["grippers"]["left"]["target_m"] == pytest.approx(
        session.gripper_limits.travel_m
    )
    session.close_gripper("right")
    right = session.status()["grippers"]["right"]
    assert right["mode"] == "contact"
    assert right["target_m"] == pytest.approx(0.0)
