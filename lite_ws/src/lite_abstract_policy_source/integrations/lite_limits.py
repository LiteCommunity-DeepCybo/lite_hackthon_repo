"""URDF 限位 → 告警钩子（**只告警，不夹取、不拒动**）。

按评审结论：限幅是下层职责；策略层只把"可疑"标注出来（标定漂移、模型输出量级异常），
阈值用 ``URDF 限位 + 标定残差``。真正的安全机制在串联最后单独设计，这里只提供接口实现。
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping

import numpy as np

from dcpolicy.types import ActionPacket, Observation


@dataclass(frozen=True)
class JointBounds:
    name: str
    lower: float
    upper: float

    def __post_init__(self) -> None:
        if not (math.isfinite(self.lower) and math.isfinite(self.upper)):
            raise ValueError(f"{self.name}: URDF 限位必须是有限值")
        if self.lower > self.upper:
            raise ValueError(f"{self.name}: lower > upper")

    @property
    def span(self) -> float:
        return self.upper - self.lower


def load_joint_bounds_urdf(path: str | Path) -> dict[str, JointBounds]:
    """从 URDF 读 revolute/prismatic 关节限位。"""
    root = ET.parse(Path(path)).getroot()
    bounds: dict[str, JointBounds] = {}
    for joint in root.iter("joint"):
        if joint.get("type") not in {"revolute", "continuous", "prismatic"}:
            continue
        limit = joint.find("limit")
        if limit is None:
            continue
        name = joint.get("name", "")
        try:
            lower = float(limit.get("lower", "nan"))
            upper = float(limit.get("upper", "nan"))
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(lower) and math.isfinite(upper)) or lower >= upper:
            continue
        bounds[name] = JointBounds(name=name, lower=lower, upper=upper)
    return bounds


class LimitWatchHook:
    """越界/非有限 → 返回告警文本；永不修改数据。"""

    name = "limit-watch"

    def __init__(
        self,
        action_bounds: Mapping[str, JointBounds],
        *,
        state_bounds: Mapping[str, JointBounds] | None = None,
        tolerance: float = 0.0,
    ) -> None:
        self._action_bounds = dict(action_bounds)
        self._state_bounds = dict(state_bounds if state_bounds is not None else action_bounds)
        self._tolerance = float(tolerance)
        if self._tolerance < 0:
            raise ValueError("tolerance（标定残差）必须 >= 0")

    def check_observation(self, obs: Observation) -> tuple[str, ...]:
        return self._check("state", obs.schema.state_names, obs.state, self._state_bounds)

    def check_action(self, packet: ActionPacket) -> tuple[str, ...]:
        return self._check("action", packet.schema.names, packet.values, self._action_bounds)

    def _check(
        self,
        label: str,
        names: Iterable[str],
        values: np.ndarray,
        bounds: Mapping[str, JointBounds],
    ) -> tuple[str, ...]:
        warnings: list[str] = []
        for name, value in zip(names, values):
            bound = bounds.get(name)
            if bound is None:
                continue
            if not math.isfinite(float(value)):
                warnings.append(f"{label}.{name}=非有限值")
                continue
            if value < bound.lower - self._tolerance or value > bound.upper + self._tolerance:
                warnings.append(
                    f"{label}.{name}={float(value):+.4f} 越界 "
                    f"[{bound.lower:+.4f}, {bound.upper:+.4f}] tol={self._tolerance:g}"
                )
        return tuple(warnings)
