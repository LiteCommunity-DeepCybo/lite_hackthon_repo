"""接口③的规划：IK + **经典 RRT** + 路径 shortcut。

设计取舍：

* 运动学（FK/IK/关节限位/碰撞）**注入**。本仓库不绑 URDF/MoveIt，测试里用 2 连杆
  平面臂的解析解，真机用 ``lite_ik_node`` / MoveIt / pinocchio 的适配器；
* 只实现经典 RRT（单查询、无渐近最优）；shortcut 负责把路径压短，效果不够再加
  RRT-Connect / RRT*（接口不变）；
* 失败即返回 ``None``：目标不可达、IK 不收敛、或迭代预算内找不到路径。
"""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np

POSITION_TOL_M = 0.01
ORIENTATION_TOL_RAD = 0.05


class RobotKinematics(Protocol):
    """规划器需要的最小运动学面。"""

    @property
    def dim(self) -> int: ...

    def joint_bounds(self) -> tuple[np.ndarray, np.ndarray]: ...

    @property
    def has_fk(self) -> bool:
        """是否提供 FK（没有 FK 时规划器跳过"目标位姿是否真的实现"的复核）。"""

    def fk(self, q: np.ndarray) -> np.ndarray:
        """关节 → 位姿（与 ``PoseLinearPlan`` 相同的 14 维约定）。"""

    def ik(self, pose: np.ndarray, seed: np.ndarray | None = None) -> np.ndarray | None:
        """位姿 → 关节；不可达返回 ``None``。"""

    def is_collision_free(self, q: np.ndarray) -> bool:
        """关节构型是否无碰撞（无模型时可恒返回 True）。"""


def pose_close(
    a: np.ndarray,
    b: np.ndarray,
    *,
    position_tol: float = POSITION_TOL_M,
    orientation_tol: float = ORIENTATION_TOL_RAD,
) -> bool:
    from .ramp import quat_angle

    for arm in range(2):
        base = arm * 7
        if float(np.linalg.norm(a[base : base + 3] - b[base : base + 3])) > position_tol:
            return False
        if quat_angle(a[base + 3 : base + 7], b[base + 3 : base + 7]) > orientation_tol:
            return False
    return True


class ClassicRRTPlanner:
    """经典 RRT：随机采样 + 最近邻 + 定步长扩展 + 目标偏置。"""

    def __init__(
        self,
        kinematics: RobotKinematics,
        *,
        step_rad: float = 0.20,
        goal_bias: float = 0.10,
        goal_tol_rad: float = 0.10,
        max_iters: int = 2000,
        seed: int = 0,
    ) -> None:
        if step_rad <= 0 or max_iters <= 0:
            raise ValueError("step_rad / max_iters 必须为正")
        self.kin = kinematics
        self.step_rad = float(step_rad)
        self.goal_bias = float(goal_bias)
        self.goal_tol_rad = float(goal_tol_rad)
        self.max_iters = int(max_iters)
        self._rng = np.random.default_rng(seed)

    # --- 对外 -----------------------------------------------------------
    def plan(
        self,
        start_q: np.ndarray,
        goal_pose: np.ndarray,
        *,
        collision_free=None,
    ) -> list[np.ndarray] | None:
        """返回从 ``start_q`` 到能实现 ``goal_pose`` 的关节路径；失败 ``None``。"""
        start = np.asarray(start_q, dtype=np.float64).reshape(-1)
        target_pose = np.asarray(goal_pose, dtype=np.float64).reshape(-1)
        goal_q = self.kin.ik(target_pose, seed=start)
        if goal_q is None:
            return None
        goal_q = np.asarray(goal_q, dtype=np.float64).reshape(-1)
        if goal_q.shape != start.shape:
            return None
        # 有 FK 时必须复核"IK 真的实现了目标位姿"，否则规划出来的终点是错的；
        # 没有 FK（例如只调 lite_ik_node 的 QueryIk）时由 IK 服务自己保证（残差/状态）。
        if getattr(self.kin, "has_fk", True) and not pose_close(self.kin.fk(goal_q), target_pose):
            return None

        if collision_free is None:
            checker = getattr(self.kin, "is_collision_free", None)
            collision_free = (
                None
                if checker is None
                else (lambda a, b: bool(checker(a)) and bool(checker(b)))
            )
        free = collision_free or (lambda a, b: True)
        nodes = [start]
        parents = [-1]
        if self._segment_ok(start, goal_q, free):
            return [start, goal_q]

        rng = self._rng
        lo, hi = self.kin.joint_bounds()
        for _ in range(self.max_iters):
            if rng.random() < self.goal_bias:
                q_rand = goal_q
            else:
                q_rand = rng.uniform(lo, hi)
            idx = self._nearest(nodes, q_rand)
            q_new = self._steer(nodes[idx], q_rand)
            if not free(nodes[idx], q_new):
                continue
            nodes.append(q_new)
            parents.append(idx)
            if float(np.linalg.norm(q_new - goal_q)) <= self.goal_tol_rad and free(q_new, goal_q):
                nodes.append(goal_q)
                parents.append(len(nodes) - 2)
                path = self._reconstruct(nodes, parents)
                return self._shortcut(path, free)
        return None

    # --- 内部 -----------------------------------------------------------
    def _nearest(self, nodes: list[np.ndarray], q: np.ndarray) -> int:
        dists = [float(np.linalg.norm(node - q)) for node in nodes]
        return int(np.argmin(dists))

    def _steer(self, q_from: np.ndarray, q_to: np.ndarray) -> np.ndarray:
        delta = q_to - q_from
        dist = float(np.linalg.norm(delta))
        if dist <= self.step_rad or dist <= 1e-12:
            return q_to.copy()
        return q_from + delta * (self.step_rad / dist)

    def _segment_ok(self, a: np.ndarray, b: np.ndarray, free) -> bool:
        if not free(a, b):
            return False
        # 中间点抽样，避免"两端合法、中间穿模"
        for t in (0.25, 0.5, 0.75):
            if not free(a + (b - a) * t, a + (b - a) * t):
                return False
        return True

    @staticmethod
    def _reconstruct(nodes: list[np.ndarray], parents: list[int]) -> list[np.ndarray]:
        path = []
        idx = len(nodes) - 1
        while idx != -1:
            path.append(nodes[idx])
            idx = parents[idx]
        return list(reversed(path))

    def _shortcut(self, path: list[np.ndarray], free, *, rounds: int = 60) -> list[np.ndarray]:
        """贪心 shortcut：能直连就跳过中间点。确定性（固定随机种子）。"""
        out = list(path)
        for _ in range(rounds):
            if len(out) <= 2:
                break
            i = int(self._rng.integers(0, len(out) - 2))
            j = int(self._rng.integers(i + 2, len(out)))
            if self._segment_ok(out[i], out[j], free):
                out = out[: i + 1] + out[j:]
        return out


_ = math
