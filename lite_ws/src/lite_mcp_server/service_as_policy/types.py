"""agent 指令的数据类型与校验（单位：米 / 单位四元数 / 弧度）。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from dcpolicy.errors import ContractError

from .errors import CommandRejected

QUATERNION_TOL = 1e-3
ARMS: tuple[str, ...] = ("left", "right")
JOINT_COUNT = 16


@dataclass(frozen=True)
class PoseTarget:
    """单臂末端位姿目标（frame 由部署配置决定，默认 world_root）。"""

    arm: str
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]  # x, y, z, w

    def __post_init__(self) -> None:
        if self.arm not in ARMS:
            raise CommandRejected(f"arm 必须是 {ARMS} 之一，收到 {self.arm!r}")
        if len(self.position) != 3 or len(self.orientation) != 4:
            raise CommandRejected("position 需要 3 个分量、orientation 需要四元数 4 个分量")
        values = (*self.position, *self.orientation)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise CommandRejected(f"位姿含非有限值：{values}")
        norm = math.sqrt(sum(q * q for q in self.orientation))
        if abs(norm - 1.0) > QUATERNION_TOL:
            # 下游会整帧拒绝；这里提前拒绝，让 agent 看到明确原因
            raise CommandRejected(f"四元数模 {norm:.6f} 偏离 1 超过 {QUATERNION_TOL}")

    def as_tuple(self) -> tuple[float, ...]:
        return (*self.position, *self.orientation)


@dataclass(frozen=True)
class JointTarget:
    """16 维关节目标（臂 14 + 夹爪 2，顺序 = LITE_JOINT_NAMES，SI：rad / m）。"""

    positions: tuple[float, ...]

    def __post_init__(self) -> None:
        values = tuple(float(v) for v in self.positions)
        object.__setattr__(self, "positions", values)
        if len(values) != JOINT_COUNT:
            raise CommandRejected(f"关节目标需要 {JOINT_COUNT} 维，收到 {len(values)}")
        if not all(math.isfinite(v) for v in values):
            raise CommandRejected("关节目标含 NaN/Inf")

    @classmethod
    def from_mapping(cls, values: dict[str, float], names: Sequence[str]) -> JointTarget:
        """按名字给（agent 更常用），缺失的维度报错而不是悄悄补零。"""
        missing = [n for n in names if n not in values]
        if missing:
            raise CommandRejected(f"关节目标缺少维度：{missing}")
        return cls(tuple(float(values[n]) for n in names))

    def as_mapping(self, names: Sequence[str]) -> dict[str, float]:
        return {name: value for name, value in zip(names, self.positions)}


def clamp_scale(scale: float, *, lo: float = 0.05, hi: float = 1.0) -> float:
    """速度缩放：agent 只能降速，不能超速。"""
    try:
        value = float(scale)
    except (TypeError, ValueError) as exc:
        raise CommandRejected(f"speed_scale 必须是数字，收到 {scale!r}") from exc
    if not math.isfinite(value):
        raise CommandRejected("speed_scale 必须有限")
    if value <= 0:
        raise CommandRejected("speed_scale 必须为正（要停请用 stop）")
    return max(lo, min(hi, value))


def ensure_finite(name: str, value: float) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError) as exc:
        raise CommandRejected(f"{name} 必须是数字，收到 {value!r}") from exc
    if not math.isfinite(v):
        raise CommandRejected(f"{name} 必须有限，收到 {v!r}")
    return v


_ = ContractError  # 保留导入：schema 校验失败时上层可统一捕获
