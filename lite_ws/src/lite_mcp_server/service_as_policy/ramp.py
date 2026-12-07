"""速度限幅插值：把"一步到位的目标"变成每拍一小步。

这是 ``service_as_policy`` 的核心：agent 只说"去这里"（可能几分钟一次），
服务端按 ``max_speed * dt`` 逐步逼近，于是运控层看到的是平滑的 30 Hz 目标流，
而不是一个 0.01 Hz 的阶跃。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

EPS_POS_M = 1e-4
EPS_ANG_RAD = 1e-3


def normalize_quat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    norm = float(np.linalg.norm(q))
    if norm <= 0.0:
        raise ValueError("四元数模为 0")
    return q / norm


def quat_slerp(a: np.ndarray, b: np.ndarray, t: float) -> np.ndarray:
    """最短路径 slerp（t∈[0,1]）；两四元数几乎重合时退化为归一化 lerp。"""
    a = normalize_quat(a)
    b = normalize_quat(b)
    dot = float(np.dot(a, b))
    if dot < 0.0:  # 走最短路径
        b = -b
        dot = -dot
    if dot > 0.9995:
        return normalize_quat(a + t * (b - a))
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta = math.sin(theta)
    wa = math.sin((1.0 - t) * theta) / sin_theta
    wb = math.sin(t * theta) / sin_theta
    return normalize_quat(wa * a + wb * b)


def quat_angle(a: np.ndarray, b: np.ndarray) -> float:
    """两个姿态之间的最小旋转角（rad）。"""
    a = normalize_quat(a)
    b = normalize_quat(b)
    dot = abs(float(np.dot(a, b)))
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


@dataclass(frozen=True)
class SpeedLimits:
    """速度上限（agent 的实际速度 = 上限 × speed_scale）。"""

    linear_m_s: float = 0.05
    angular_rad_s: float = 0.5
    joint_rad_s: float = 0.5
    gripper_m_s: float = 0.02

    def __post_init__(self) -> None:
        for name in ("linear_m_s", "angular_rad_s", "joint_rad_s", "gripper_m_s"):
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ValueError(f"{name} 必须为正的有限数，收到 {value!r}")


@dataclass
class PoseRamp:
    """单臂位姿的逐步逼近器。``target`` 由 agent 设置，``current`` 每拍推进。"""

    current_position: np.ndarray
    current_orientation: np.ndarray

    def step(
        self,
        target_position: np.ndarray,
        target_orientation: np.ndarray,
        *,
        limits: SpeedLimits,
        scale: float,
        dt: float,
    ) -> tuple[np.ndarray, np.ndarray, bool]:
        """返回 ``(position, orientation, reached)``。"""
        tgt_pos = np.asarray(target_position, dtype=np.float64)
        tgt_quat = normalize_quat(target_orientation)

        delta = tgt_pos - self.current_position
        dist = float(np.linalg.norm(delta))
        max_step = limits.linear_m_s * scale * dt
        if dist <= max(EPS_POS_M, max_step):
            new_pos = tgt_pos.copy()
        else:
            new_pos = self.current_position + delta * (max_step / dist)

        ang = quat_angle(self.current_orientation, tgt_quat)
        max_ang = limits.angular_rad_s * scale * dt
        if ang <= max(EPS_ANG_RAD, max_ang):
            new_quat = tgt_quat.copy()
        else:
            new_quat = quat_slerp(self.current_orientation, tgt_quat, max_ang / ang)

        self.current_position = new_pos
        self.current_orientation = new_quat
        reached = bool(
            np.linalg.norm(tgt_pos - new_pos) <= EPS_POS_M and quat_angle(new_quat, tgt_quat) <= EPS_ANG_RAD
        )
        return new_pos.copy(), new_quat.copy(), reached


def step_vector(
    current: np.ndarray,
    target: np.ndarray,
    *,
    max_rate: float,
    scale: float,
    dt: float,
) -> tuple[np.ndarray, bool]:
    """关节向量（或其子集）的逐步逼近；返回 ``(values, reached)``。"""
    delta = np.asarray(target, dtype=np.float64) - np.asarray(current, dtype=np.float64)
    max_step = max_rate * scale * dt
    if max_step <= 0:
        return np.asarray(current, dtype=np.float64).copy(), bool(np.all(delta == 0))
    biggest = float(np.max(np.abs(delta))) if delta.size else 0.0
    if biggest <= max_step:
        return np.asarray(target, dtype=np.float64).copy(), True
    return np.asarray(current, dtype=np.float64) + delta * (max_step / biggest), False
