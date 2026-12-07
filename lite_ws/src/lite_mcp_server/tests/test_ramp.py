"""插值：速度限幅、最短路径姿态、关节步长。"""

from __future__ import annotations

import math

import numpy as np
import pytest

from service_as_policy.ramp import (
    PoseRamp,
    SpeedLimits,
    quat_angle,
    quat_slerp,
    step_vector,
)

DT = 1 / 30


def test_pose_step_is_speed_limited() -> None:
    ramp = PoseRamp(np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    pos, _, reached = ramp.step(
        np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 1.0]),
        limits=SpeedLimits(linear_m_s=0.05), scale=1.0, dt=DT,
    )
    assert not reached
    assert pos[0] == pytest.approx(0.05 * DT)


def test_pose_reaches_target_and_stays() -> None:
    ramp = PoseRamp(np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    for _ in range(400):
        pos, quat, reached = ramp.step(
            np.array([0.1, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 1.0]),
            limits=SpeedLimits(linear_m_s=1.0), scale=1.0, dt=DT,
        )
        if reached:
            break
    assert reached
    np.testing.assert_allclose(pos, [0.1, 0.0, 0.0], atol=1e-9)


def test_speed_scale_only_slows_down() -> None:
    ramp = PoseRamp(np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    pos, _, _ = ramp.step(
        np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 0.0, 1.0]),
        limits=SpeedLimits(linear_m_s=0.05), scale=0.5, dt=DT,
    )
    assert pos[0] == pytest.approx(0.05 * 0.5 * DT)


def test_quat_slerp_takes_shortest_path() -> None:
    q0 = np.array([0.0, 0.0, 0.0, 1.0])
    # 绕 z 转 350°（等价 -10°）：最短路径只有 10°
    theta = math.radians(350.0)
    q1 = np.array([0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2)])
    assert quat_angle(q0, q1) == pytest.approx(math.radians(10.0), rel=1e-6)
    mid = quat_slerp(q0, q1, 0.5)
    assert quat_angle(q0, mid) < math.radians(10.0)


def test_pose_rotation_is_limited_per_tick() -> None:
    q0 = np.array([0.0, 0.0, 0.0, 1.0])
    theta = math.radians(90.0)
    q1 = np.array([0.0, 0.0, math.sin(theta / 2), math.cos(theta / 2)])
    ramp = PoseRamp(np.zeros(3), q0)
    _, quat, reached = ramp.step(
        np.zeros(3), q1, limits=SpeedLimits(angular_rad_s=0.5), scale=1.0, dt=DT
    )
    assert not reached
    assert quat_angle(q0, quat) == pytest.approx(0.5 * DT, rel=1e-6)


def test_step_vector_limits_by_largest_component() -> None:
    current = np.zeros(3)
    target = np.array([0.1, 0.05, 0.0])
    values, reached = step_vector(current, target, max_rate=0.3, scale=1.0, dt=DT)
    assert not reached
    assert float(np.max(np.abs(values))) == pytest.approx(0.3 * DT)
    # 方向保持
    assert values[1] / values[0] == pytest.approx(0.5)


def test_step_vector_reaches_exactly() -> None:
    values, reached = step_vector(np.zeros(2), np.array([0.001, 0.0]), max_rate=1.0, scale=1.0, dt=DT)
    assert reached
    np.testing.assert_allclose(values, [0.001, 0.0])


def test_invalid_speed_limits_are_rejected() -> None:
    with pytest.raises(ValueError):
        SpeedLimits(linear_m_s=0.0)
