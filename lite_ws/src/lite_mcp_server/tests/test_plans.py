"""三条轨迹：线性、位姿线性+slerp、三次多项式路径。"""

from __future__ import annotations

import math

import numpy as np
import pytest

from service_as_policy.plans import (
    JointCubicPathPlan,
    JointLinearPlan,
    PoseLinearPlan,
    cubic_path_duration,
    joint_duration,
    pose_duration,
    smoothstep,
)

IDENTITY = (0.0, 0.0, 0.0, 1.0)


def test_smoothstep_is_ease_in_out() -> None:
    assert smoothstep(0.0) == 0.0 and smoothstep(1.0) == 1.0
    assert smoothstep(0.5) == pytest.approx(0.5)
    assert smoothstep(0.25) < 0.25
    assert smoothstep(0.75) > 0.75


def test_joint_linear_is_constant_velocity() -> None:
    plan = JointLinearPlan(np.zeros(16), np.full(16, 0.4), 2.0)
    for s in (0.25, 0.5, 0.75):
        np.testing.assert_allclose(plan.sample(s), np.full(16, 0.4 * s), atol=1e-12)


def test_pose_linear_uses_slerp_for_orientation() -> None:
    theta = math.radians(90.0)
    start = np.r_[[0.0, 0.0, 0.0], IDENTITY, [0.0, 0.0, 0.0], IDENTITY]
    goal = np.r_[[1.0, 0.0, 0.0], [0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2)], [0.0, 0.0, 0.0], IDENTITY]
    plan = PoseLinearPlan(start=start, goal=goal, duration_s=1.0)
    mid = plan.sample(0.5)
    assert mid[0] == pytest.approx(0.5)                     # 位置线性
    assert mid[3] == pytest.approx(0.0, abs=1e-12)          # 四元数 x 分量仍为 0
    assert 0.0 < abs(mid[5]) < math.sin(theta / 2)          # 姿态按 slerp 走了一半
    np.testing.assert_allclose(plan.sample(1.0), goal, atol=1e-12)


def test_cubic_path_passes_through_waypoints_in_order() -> None:
    waypoints = np.vstack([np.zeros(16), np.full(16, 0.5), np.ones(16)])
    plan = JointCubicPathPlan(waypoints=waypoints, duration_s=2.0)
    # 路径按弦长参数化：s=0.5 时应落在中间 waypoint（弦长对称）
    np.testing.assert_allclose(plan.sample(0.5), np.full(16, 0.5), atol=1e-9)
    assert plan.sample(0.02)[0] < plan.sample(0.5)[0] < plan.sample(0.98)[0]
    assert plan.describe()["waypoints"] == 3
    assert plan.path_length == pytest.approx(np.sqrt(16) * 1.0, rel=1e-6)


def test_cubic_path_rejects_degenerate_input() -> None:
    with pytest.raises(ValueError):
        JointCubicPathPlan(waypoints=np.zeros((1, 16)), duration_s=1.0)
    with pytest.raises(ValueError):
        JointCubicPathPlan(waypoints=np.zeros((3, 16)), duration_s=1.0)


def test_durations_follow_speed_limits() -> None:
    start = np.zeros(16)
    goal = np.zeros(16)
    goal[0] = 0.5  # 0.5 rad / 0.5 rad/s = 1 s
    assert joint_duration(start, goal, joint_rad_s=0.5, gripper_m_s=0.02) == pytest.approx(1.0)

    pose_start = np.r_[[0.0, 0.0, 0.0], IDENTITY, [0.0, 0.0, 0.0], IDENTITY]
    pose_goal = pose_start.copy()
    pose_goal[0] = 0.1  # 0.1 m / 0.05 m/s = 2 s
    assert pose_duration(
        pose_start, pose_goal, linear_m_s=0.05, angular_rad_s=0.5
    ) == pytest.approx(2.0)


def test_cubic_path_duration_accumulates_chords() -> None:
    waypoints = np.vstack([np.zeros(16), np.full(16, 0.25), np.full(16, 0.5)])
    duration = cubic_path_duration(waypoints, joint_rad_s=0.5, gripper_m_s=0.02)
    # 两段各 0.25 rad → 0.5 rad / 0.5 rad/s = 1 s（弦长按 14 臂 + 2 夹爪分别算）
    assert duration > 0.5
