"""三条下发接口共用的"轨迹"抽象。

三个接口输出空间不同（关节 / 位姿 / 关节），但"给一个 s∈[0,1] 取当前点"是同一件事：

* :class:`JointLinearPlan`   —— 接口①：关节空间**线性**插值，等速直通；
* :class:`PoseLinearPlan`    —— 接口②：位置**线性**、姿态**slerp**，等速直通；
* :class:`JointCubicPathPlan`—— 接口③：沿 RRT 路径，用**三次多项式**做时间缩放。

时间参数化：``s = clamp((now - t0) / duration)``，所以轨迹是"按时间可复现"的，
不依赖 tick 抖动；服务端每拍只采样。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Protocol

import numpy as np

from .ramp import quat_angle, quat_slerp

ARM_DIM = 14  # 双臂 7×2；16 维里的前 14（后两维是夹爪）


class Plan(Protocol):
    output_space: str
    duration_s: float

    def sample(self, s: float) -> np.ndarray: ...

    def describe(self) -> dict[str, Any]: ...


def _clamp01(s: float) -> float:
    return 0.0 if s <= 0.0 else (1.0 if s >= 1.0 else float(s))


def smoothstep(s: float) -> float:
    """三次多项式时间缩放：``3s² − 2s³``（起止速度为零，C¹ 连续）。"""
    x = _clamp01(s)
    return x * x * (3.0 - 2.0 * x)


@dataclass
class JointLinearPlan:
    """接口①：关节空间线性插值（等速）。"""

    start: np.ndarray
    goal: np.ndarray
    duration_s: float
    output_space: str = "joints"

    def __post_init__(self) -> None:
        self.start = np.asarray(self.start, dtype=np.float64).copy()
        self.goal = np.asarray(self.goal, dtype=np.float64).copy()
        if self.start.shape != self.goal.shape:
            raise ValueError("start/goal 维度不一致")
        if not (math.isfinite(self.duration_s) and self.duration_s > 0):
            raise ValueError(f"duration_s 必须为正，收到 {self.duration_s!r}")

    def sample(self, s: float) -> np.ndarray:
        u = _clamp01(s)
        return self.start + (self.goal - self.start) * u

    def describe(self) -> dict[str, Any]:
        return {"kind": "joint_linear", "duration_s": self.duration_s, "dof": int(self.start.size)}


@dataclass
class PoseLinearPlan:
    """接口②：位置线性 + 姿态 slerp（等速）。values 为 14 维（双臂 x,y,z,q）。"""

    start: np.ndarray
    goal: np.ndarray
    duration_s: float
    output_space: str = "pose"

    def __post_init__(self) -> None:
        self.start = np.asarray(self.start, dtype=np.float64).copy()
        self.goal = np.asarray(self.goal, dtype=np.float64).copy()
        if self.start.size != 14 or self.goal.size != 14:
            raise ValueError("位姿轨迹需要 14 维（双臂 x,y,z,qx,qy,qz,qw）")
        if not (math.isfinite(self.duration_s) and self.duration_s > 0):
            raise ValueError(f"duration_s 必须为正，收到 {self.duration_s!r}")

    def sample(self, s: float) -> np.ndarray:
        u = _clamp01(s)
        out = np.empty(14, dtype=np.float64)
        for arm in range(2):
            base = arm * 7
            p0, p1 = self.start[base : base + 3], self.goal[base : base + 3]
            q0, q1 = self.start[base + 3 : base + 7], self.goal[base + 3 : base + 7]
            out[base : base + 3] = p0 + (p1 - p0) * u
            out[base + 3 : base + 7] = quat_slerp(q0, q1, u)
        return out

    def describe(self) -> dict[str, Any]:
        return {"kind": "pose_linear", "duration_s": self.duration_s}


@dataclass
class JointCubicPathPlan:
    """接口③：沿关节路径走，时间上用三次多项式（起止速度为零）。

    路径按**关节空间弦长**参数化：先算累积弦长 ``u_i``，再按 ``smoothstep(s)``
    映射到弦长位置并在相邻 waypoint 间线性插值。这样 waypoint 之间不会停顿，
    起止又是缓入缓出。
    """

    waypoints: np.ndarray  # (N, D)
    duration_s: float
    output_space: str = "joints"

    def __post_init__(self) -> None:
        pts = np.asarray(self.waypoints, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] < 2:
            raise ValueError("路径至少需要 2 个 waypoint，且形状为 (N, D)")
        if not (math.isfinite(self.duration_s) and self.duration_s > 0):
            raise ValueError(f"duration_s 必须为正，收到 {self.duration_s!r}")
        self.waypoints = pts.copy()
        chords = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(chords)])
        total = float(cum[-1])
        if total <= 1e-12:
            raise ValueError("路径长度为 0")
        self._cum = cum / total

    @property
    def path_length(self) -> float:
        return float(np.sum(np.linalg.norm(np.diff(self.waypoints, axis=0), axis=1)))

    def sample(self, s: float) -> np.ndarray:
        u = smoothstep(s)
        idx = int(np.searchsorted(self._cum, u, side="right") - 1)
        idx = max(0, min(idx, len(self.waypoints) - 2))
        span = self._cum[idx + 1] - self._cum[idx]
        local = 0.0 if span <= 1e-12 else (u - self._cum[idx]) / span
        return self.waypoints[idx] + (self.waypoints[idx + 1] - self.waypoints[idx]) * local

    def describe(self) -> dict[str, Any]:
        return {
            "kind": "joint_cubic_path",
            "duration_s": self.duration_s,
            "waypoints": int(self.waypoints.shape[0]),
            "path_length_rad": self.path_length,
        }


# --- 时长估计 ---------------------------------------------------------------
def joint_duration(
    start: np.ndarray,
    goal: np.ndarray,
    *,
    joint_rad_s: float,
    gripper_m_s: float,
    speed_scale: float = 1.0,
    min_duration_s: float = 0.2,
) -> float:
    """等速走完这段关节距离需要多久（臂用 rad/s、夹爪用 m/s）。"""
    delta = np.abs(np.asarray(goal, dtype=np.float64) - np.asarray(start, dtype=np.float64))
    arm = float(np.max(delta[:ARM_DIM])) if delta.size >= ARM_DIM else 0.0
    grip = float(np.max(delta[ARM_DIM:])) if delta.size > ARM_DIM else 0.0
    t_arm = arm / (joint_rad_s * speed_scale)
    t_grip = grip / (gripper_m_s * speed_scale)
    return max(min_duration_s, t_arm, t_grip)


def pose_duration(
    start: np.ndarray,
    goal: np.ndarray,
    *,
    linear_m_s: float,
    angular_rad_s: float,
    speed_scale: float = 1.0,
    min_duration_s: float = 0.2,
) -> float:
    """等速走完这段位姿需要多久（取平移/旋转两者较慢的那个）。"""
    dist = 0.0
    ang = 0.0
    for arm in range(2):
        base = arm * 7
        dist = max(dist, float(np.linalg.norm(goal[base : base + 3] - start[base : base + 3])))
        ang = max(ang, quat_angle(start[base + 3 : base + 7], goal[base + 3 : base + 7]))
    t_lin = dist / (linear_m_s * speed_scale)
    t_ang = ang / (angular_rad_s * speed_scale)
    return max(min_duration_s, t_lin, t_ang)


def cubic_path_duration(
    waypoints: np.ndarray,
    *,
    joint_rad_s: float,
    gripper_m_s: float,
    speed_scale: float = 1.0,
    min_duration_s: float = 0.3,
) -> float:
    """沿路径的总时长：按每段弦长/速度累加（三次缩放不改变平均速度量级）。"""
    pts = np.asarray(waypoints, dtype=np.float64)
    chords = np.diff(pts, axis=0)
    arm_len = float(np.sum(np.linalg.norm(chords[:, :ARM_DIM], axis=1))) if chords.size else 0.0
    grip_len = float(np.sum(np.abs(chords[:, ARM_DIM:]))) if pts.shape[1] > ARM_DIM else 0.0
    t_arm = arm_len / (joint_rad_s * speed_scale)
    t_grip = grip_len / (gripper_m_s * speed_scale)
    return max(min_duration_s, t_arm, t_grip)
