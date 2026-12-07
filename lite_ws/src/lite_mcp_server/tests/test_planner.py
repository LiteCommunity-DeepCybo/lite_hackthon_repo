"""接口③：经典 RRT 的可行/失败语义，以及 session 的全局位姿入口。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock

from service_as_policy.errors import CommandRejected
from service_as_policy.planner import ClassicRRTPlanner, pose_close
from service_as_policy.planner_service import InProcessPlanner
from service_as_policy.session import MotionSession
from service_as_policy.types import PoseTarget

from .fake_kinematics import (
    FakeDualArmKinematics,
    LyingFkKinematics,
    TwoJointKinematics,
    UnreachableKinematics,
)


def goal_pose(q0: float, q1: float) -> np.ndarray:
    pose = np.zeros(14)
    pose[0], pose[1] = q0, q1
    pose[3:7] = (0.0, 0.0, 0.0, 1.0)
    pose[10:14] = (0.0, 0.0, 0.0, 1.0)
    return pose


def test_planner_finds_direct_path_when_unobstructed() -> None:
    planner = ClassicRRTPlanner(TwoJointKinematics())
    path = planner.plan(np.zeros(2), goal_pose(1.0, 0.5))
    assert path is not None and len(path) >= 2
    np.testing.assert_allclose(path[0], np.zeros(2))
    np.testing.assert_allclose(path[-1], [1.0, 0.5], atol=1e-6)


def test_planner_returns_none_when_ik_fails() -> None:
    planner = ClassicRRTPlanner(UnreachableKinematics())
    assert planner.plan(np.zeros(2), goal_pose(1.0, 0.0)) is None


def test_planner_rejects_ik_that_does_not_achieve_pose() -> None:
    """有 FK 时，IK 解必须真的实现目标位姿，否则规划结果没有意义。"""
    planner = ClassicRRTPlanner(LyingFkKinematics())
    assert planner.plan(np.zeros(2), goal_pose(1.0, 0.0)) is None


def test_planner_routes_around_obstacle() -> None:
    # 关节空间墙：q0 > 0.2 时禁止 |q1| < 0.3（直线必穿墙）
    def blocked(q: np.ndarray) -> bool:
        return bool(q[0] > 0.2 and abs(q[1]) < 0.3)

    kin = TwoJointKinematics(collision_free=lambda q: not blocked(q))
    planner = ClassicRRTPlanner(kin, step_rad=0.15, max_iters=4000, seed=7)
    # 目标本身必须在墙外（|q1| >= 0.3），否则"不可达"是正确行为
    path = planner.plan(np.zeros(2), goal_pose(1.0, 0.5))
    assert path is not None
    assert len(path) > 2, "必须绕行而不是直连"
    for q in path:
        assert not blocked(q), "路径不能穿过障碍"
    assert max(abs(q[1]) for q in path) >= 0.3 - 1e-9


def test_planner_is_deterministic_for_same_seed() -> None:
    def blocked(q):
        return bool(q[0] > 0.3 and abs(q[1]) < 0.2)

    kin = TwoJointKinematics(collision_free=lambda q: not blocked(q))
    a = ClassicRRTPlanner(kin, seed=3).plan(np.zeros(2), goal_pose(1.0, 0.6))
    b = ClassicRRTPlanner(kin, seed=3).plan(np.zeros(2), goal_pose(1.0, 0.6))
    assert a is not None and b is not None
    assert len(a) == len(b)
    for pa, pb in zip(a, b):
        np.testing.assert_allclose(pa, pb)


# --- session 的 ③ 入口 -------------------------------------------------------
def dual_arm_session(*, planner_max_iters: int = 3000) -> tuple[MotionSession, FakeClock]:
    clock = FakeClock(domain="control")
    kin = FakeDualArmKinematics()

    def read_pose():
        q = np.zeros(14)
        pose = kin.fk(q)
        out = {}
        for i, arm in enumerate(("left", "right")):
            base = i * 7
            out[arm] = PoseTarget(arm, tuple(pose[base : base + 3]), tuple(pose[base + 3 : base + 7]))
        return out

    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=read_pose,
        control_period=1 / 30,
        planner_service=InProcessPlanner(ClassicRRTPlanner(kin, max_iters=planner_max_iters, seed=5)),
    )
    session.arm(confirm=True)
    return session, clock


def test_pose_global_is_advertised_only_with_a_planner_service() -> None:
    clock = FakeClock(domain="control")
    plain = MotionSession(clock=clock, read_state=lambda: np.zeros(16), read_pose=lambda: {})
    assert "pose_global" not in plain.available_interfaces

    session, _ = dual_arm_session()
    assert "pose_global" in session.available_interfaces
    assert session.status()["interfaces"] == ["joint_linear", "pose_linear", "pose_global"]


def test_pose_global_requests_asynchronously_then_streams_joint_targets() -> None:
    session, clock = dual_arm_session()
    # 左臂目标：平面内 (0.30, 0.10, 0.0) —— 超过位姿直通的 0.15 m 余量，必须用规划
    session.move_pose_global(PoseTarget("left", (0.30, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    assert session.status()["planning"] is not None, "请求已发出，但结果还没回来"
    assert session.status()["plan"] is None

    result = session.poll_plan(clock.now())
    assert result is not None and result.ok
    status = session.status()
    assert status["planning"] is None
    assert status["plan"]["kind"] == "joint_cubic_path"
    assert status["plan"]["waypoints"] >= 2
    assert status["mode"] == "joints"

    samples = []
    for _ in range(5):
        clock.advance(1 / 30)
        value = session.step_joints(clock.now())
        assert value is not None and value.shape == (16,)
        samples.append(value[:2].copy())
    # 三次多项式起速为 0：第一拍几乎没动（smoothstep'(0)=0）
    assert np.linalg.norm(samples[0]) < 0.05


def test_pose_global_failure_is_explained() -> None:
    """超出臂展（0.4 m）的目标：规划失败要留下可读原因，而不是静默不动。"""
    session, clock = dual_arm_session()
    session.move_pose_global(PoseTarget("left", (0.9, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    result = session.poll_plan(clock.now())
    assert result is not None and not result.ok
    status = session.status()
    assert status["plan"] is None
    assert "RRT" in (status["last_plan_error"] or "")
    assert status["counters"]["plan_failures"] == 1


def test_pose_global_without_planner_is_rejected() -> None:
    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: np.zeros(16),
        read_pose=lambda: {},
    )
    session.arm(confirm=True)
    with pytest.raises(CommandRejected, match="规划服务"):
        session.move_pose_global(PoseTarget("left", (0.3, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))


def test_duration_cap_is_enforced_when_plan_arrives() -> None:
    session, clock = dual_arm_session()
    session.max_duration_s = 0.1
    session.move_pose_global(PoseTarget("left", (0.30, 0.10, 0.0), (0.0, 0.0, 0.0, 1.0)))
    session.poll_plan(clock.now())
    status = session.status()
    assert status["plan"] is None
    assert "超过上限" in (status["last_plan_error"] or "")


def test_pose_close_tolerance() -> None:
    a = goal_pose(0.0, 0.0)
    b = goal_pose(0.0, 0.0)
    b[0] = 0.005
    assert pose_close(a, b)
    b[0] = 0.05
    assert not pose_close(a, b)
