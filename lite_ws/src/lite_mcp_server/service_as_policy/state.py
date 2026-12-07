"""Read-only robot state snapshots exposed to the agent.

Pure Python (no rclpy): the ROS-specific producers live in ``ros_io`` and are
injected as a :class:`RobotStateProvider`, so the tools and their tests do not
need ROS.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol, Sequence

import numpy as np

GRIPPER_TRAVEL_M = 0.047  # lite URDF prismatic upper limit


def _normalize(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    n = float(np.linalg.norm(q))
    if n <= 0.0:
        raise ValueError("zero-norm quaternion")
    return q / n


def _conj(q: np.ndarray) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]], dtype=np.float64)


def _qmul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ],
        dtype=np.float64,
    )


def twist_from_poses(
    p0: Sequence[float],
    q0: Sequence[float],
    t0: float,
    p1: Sequence[float],
    q1: Sequence[float],
    t1: float,
    *,
    min_dt: float = 1e-4,
) -> tuple[tuple[float, float, float], tuple[float, float, float]] | None:
    """Finite-difference twist between two timed poses (world frame).

    Returns ``(linear_velocity[m/s], angular_velocity[rad/s])`` or ``None`` when
    the time delta is too small to be meaningful. Angular velocity is derived
    from the quaternion difference ``q1 * conj(q0)`` (shortest arc).
    """
    dt = float(t1) - float(t0)
    if dt < min_dt:
        return None
    v = (np.asarray(p1, dtype=np.float64) - np.asarray(p0, dtype=np.float64)) / dt
    dq = _qmul(_normalize(np.asarray(q1, dtype=np.float64)), _conj(_normalize(np.asarray(q0, dtype=np.float64))))
    if dq[3] < 0.0:  # shortest arc
        dq = -dq
    vec = dq[:3]
    s = float(np.linalg.norm(vec))
    if s < 1e-12:
        w = np.zeros(3, dtype=np.float64)
    else:
        angle = 2.0 * math.atan2(s, max(-1.0, min(1.0, dq[3])))
        w = vec / s * (angle / dt)
    return tuple(float(x) for x in v), tuple(float(x) for x in w)


@dataclass(frozen=True)
class JointStateSnapshot:
    """One joint-state sample (all attributes are SI: rad, rad/s, N·m)."""

    names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float | None, ...] | None = None
    efforts: tuple[float | None, ...] | None = None
    stamp_s: float | None = None
    age_s: float | None = None

    def by_name(self) -> dict[str, dict[str, float | None]]:
        """Per-joint dict. Units: revolute joints rad / rad·s⁻¹ / N·m; grippers m / m·s⁻¹ / N."""
        out: dict[str, dict[str, float | None]] = {}
        for i, name in enumerate(self.names):
            velocity = None if self.velocities is None else self.velocities[i]
            effort = None if self.efforts is None else self.efforts[i]
            out[name] = {
                "position": float(self.positions[i]),
                "velocity": None if velocity is None else float(velocity),
                "effort": None if effort is None else float(effort),
            }
        return out


@dataclass(frozen=True)
class EeStateSnapshot:
    """End-effector pose (and optionally an estimated twist) for one arm."""

    arm: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    frame: str
    linear_velocity: tuple[float, float, float] | None = None
    angular_velocity: tuple[float, float, float] | None = None
    age_s: float | None = None
    velocity_estimated: bool = True


class RobotStateProvider(Protocol):
    """Read-only state source; every method may return ``None`` (no data yet)."""

    def joint_state(self) -> JointStateSnapshot | None: ...

    def ee_state(self) -> tuple[EeStateSnapshot, ...] | None: ...


def gripper_report(snapshot: JointStateSnapshot) -> dict[str, dict[str, float | None]]:
    """Gripper opening in metres plus the normalised fraction of the 0.047 m travel."""
    by_name = snapshot.by_name()
    out: dict[str, dict[str, float | None]] = {}
    for arm in ("left", "right"):
        key = f"{arm}_gripper"
        entry = by_name.get(key)
        if entry is None:
            out[arm] = {"opening_m": None, "opening_fraction": None}
            continue
        opening = entry["position"]
        out[arm] = {
            "opening_m": opening,
            "opening_fraction": None if opening is None else max(0.0, min(1.0, opening / GRIPPER_TRAVEL_M)),
        }
    return out
