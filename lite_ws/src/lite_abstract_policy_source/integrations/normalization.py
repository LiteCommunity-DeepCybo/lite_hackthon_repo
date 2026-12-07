"""客户端侧归一化 step（**可选**）。

openpi 默认在服务端做归一化/反归一化，所以这条链路通常不需要它；只有当训练栈把
统计量搬到机器人侧时才挂到这里，避免核心抽象层被某个训练框架的约定污染。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping

import numpy as np

from dcpolicy.errors import SchemaError
from dcpolicy.pipeline import Step, register_step
from dcpolicy.schema import ActionSchema
from dcpolicy.types import ActionPacket


@dataclass(frozen=True)
class NormStats:
    mean: tuple[float, ...]
    std: tuple[float, ...]

    def __post_init__(self) -> None:
        if len(self.mean) != len(self.std):
            raise ValueError("NormStats.mean/std 长度必须一致")
        if any(s <= 0 for s in self.std):
            raise ValueError("NormStats.std 必须全为正")

    @property
    def dim(self) -> int:
        return len(self.mean)

    def to_dict(self) -> dict[str, Any]:
        return {"mean": list(self.mean), "std": list(self.std)}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> NormStats:
        return cls(mean=tuple(data["mean"]), std=tuple(data["std"]))


@register_step
class UnnormalizeStep(Step):
    """``x * std + mean``：模型坐标 → 物理量。"""

    name = "unnormalize"

    def __init__(self, stats: NormStats) -> None:
        self.stats = stats

    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        if schema.ndim != self.stats.dim:
            raise SchemaError(f"{self.name}: 统计量维度 {self.stats.dim} != schema 维度 {schema.ndim}")
        return schema

    def __call__(self, packet: ActionPacket, obs=None) -> ActionPacket:
        mean = np.asarray(self.stats.mean, dtype=np.float64)
        std = np.asarray(self.stats.std, dtype=np.float64)
        return ActionPacket(
            values=packet.values * std + mean,
            schema=packet.schema,
            t_predict=packet.t_predict,
            t_target=packet.t_target,
            source=packet.source,
            chunk=packet.chunk,
            clock_domain=packet.clock_domain,
            meta=packet.meta,
        )

    def get_config(self) -> dict[str, Any]:
        return {"stats": self.stats.to_dict()}


@register_step
class NormalizeStep(Step):
    """``(x - mean) / std``：物理量 → 模型坐标（采集侧对齐训练分布用）。"""

    name = "normalize"

    def __init__(self, stats: NormStats) -> None:
        self.stats = stats

    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        if schema.ndim != self.stats.dim:
            raise SchemaError(f"{self.name}: 统计量维度 {self.stats.dim} != schema 维度 {schema.ndim}")
        return schema

    def __call__(self, packet: ActionPacket, obs=None) -> ActionPacket:
        mean = np.asarray(self.stats.mean, dtype=np.float64)
        std = np.asarray(self.stats.std, dtype=np.float64)
        return ActionPacket(
            values=(packet.values - mean) / std,
            schema=packet.schema,
            t_predict=packet.t_predict,
            t_target=packet.t_target,
            source=packet.source,
            chunk=packet.chunk,
            clock_domain=packet.clock_domain,
            meta=packet.meta,
        )

    def get_config(self) -> dict[str, Any]:
        return {"stats": self.stats.to_dict()}
