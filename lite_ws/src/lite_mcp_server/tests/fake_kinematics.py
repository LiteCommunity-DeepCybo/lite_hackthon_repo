"""测试用运动学：2 关节抽象臂（测 RRT）+ 双臂平面臂（测 session 的全局接口）。"""

from __future__ import annotations

import math
from typing import Callable

import numpy as np

IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)


class TwoJointKinematics:
    """dim=2；fk 把 (q0,q1) 塞进 14 维位姿的前两个位置分量（够 planner 校验用）。"""

    dim = 2
    has_fk = True

    def __init__(self, *, collision_free: Callable[[np.ndarray], bool] | None = None) -> None:
        self._collision_free = collision_free

    def joint_bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return np.array([-math.pi, -math.pi]), np.array([math.pi, math.pi])

    def fk(self, q: np.ndarray) -> np.ndarray:
        out = np.zeros(14, dtype=np.float64)
        out[0], out[1] = float(q[0]), float(q[1])
        out[3:7] = IDENTITY_Q
        out[10:14] = IDENTITY_Q
        return out

    def ik(self, pose: np.ndarray, seed: np.ndarray | None = None) -> np.ndarray | None:
        return np.array([float(pose[0]), float(pose[1])])

    def is_collision_free(self, q: np.ndarray) -> bool:
        if self._collision_free is None:
            return True
        return bool(self._collision_free(np.asarray(q, dtype=np.float64)))


class UnreachableKinematics(TwoJointKinematics):
    def ik(self, pose, seed=None):
        return None


class LyingFkKinematics(TwoJointKinematics):
    """IK 说能到，FK 却对不上：规划器必须拒绝。"""

    def fk(self, q: np.ndarray) -> np.ndarray:
        out = super().fk(q)
        out[0] += 1.0
        return out


class FakeDualArmKinematics:
    """双臂 2 连杆平面臂：q[0],q[1] 决定 xy，q[2] 决定 z，其余关节保持 seed。"""

    dim = 14
    has_fk = True
    L1 = 0.20
    L2 = 0.20

    def joint_bounds(self) -> tuple[np.ndarray, np.ndarray]:
        lo = np.full(14, -math.pi)
        hi = np.full(14, math.pi)
        lo[2::7] = -0.5
        hi[2::7] = 0.5
        return lo, hi

    def fk(self, q: np.ndarray) -> np.ndarray:
        out = np.empty(14, dtype=np.float64)
        for arm in range(2):
            base = arm * 7
            q0, q1, q2 = float(q[base]), float(q[base + 1]), float(q[base + 2])
            out[base] = self.L1 * math.cos(q0) + self.L2 * math.cos(q0 + q1)
            out[base + 1] = self.L1 * math.sin(q0) + self.L2 * math.sin(q0 + q1)
            out[base + 2] = q2
            out[base + 3 : base + 7] = IDENTITY_Q
        return out

    def ik(self, pose: np.ndarray, seed: np.ndarray | None = None) -> np.ndarray | None:
        seed_q = np.zeros(14) if seed is None else np.asarray(seed, dtype=np.float64).copy()
        out = seed_q.copy()
        for arm in range(2):
            base = arm * 7
            x, y, z = float(pose[base]), float(pose[base + 1]), float(pose[base + 2])
            r2 = x * x + y * y
            c2 = (r2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
            if not (-1.0 <= c2 <= 1.0):
                return None
            q1 = -math.acos(c2)  # elbow-up
            q0 = math.atan2(y, x) - math.atan2(
                self.L2 * math.sin(q1), self.L1 + self.L2 * math.cos(q1)
            )
            if abs(z) > 0.5:
                return None
            out[base] = q0
            out[base + 1] = q1
            out[base + 2] = z
        return out

    def is_collision_free(self, q: np.ndarray) -> bool:
        return True
