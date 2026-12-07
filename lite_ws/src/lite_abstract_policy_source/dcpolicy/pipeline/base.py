"""L4：动作变换管线 —— 只有基类、注册表与**语义转换**。

保留的 step 是最小集合：``Identity``（占位）、``DeltaToAbsolute`` / ``RelativeToAbsolute``
（它们是 ``Semantics`` 的对偶：凡是产出 RELATIVE/DELTA 的源，都必须有对应的转换）。
数值整形（限幅、归一化、限速……）属于具体实现或下游，不放进核心层：

* 限幅 → 下层安全设计；需要告警用 :mod:`dcpolicy.hooks`；
* 归一化 → 训练/服务侧（openpi 在服务端做）；需要客户端做时用 ``integrations/normalization.py``。
"""

from __future__ import annotations

import abc
from typing import Any, Mapping, Sequence

import numpy as np

from ..errors import SchemaError
from ..schema import ActionSchema, Semantics
from ..types import ActionPacket, Observation


class Step(abc.ABC):
    """单步变换。"""

    name: str = "step"

    @abc.abstractmethod
    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        """声明本步如何改变契约（形状/语义/单位），不跑数据。"""

    def __call__(self, packet: ActionPacket, obs: Observation | None = None) -> ActionPacket:
        """数值变换。默认透传。"""
        return packet

    def reset(self) -> None:
        """清空跨拍状态（delta 累积器等）。"""

    def get_config(self) -> dict[str, Any]:
        return {}

    def __repr__(self) -> str:
        return f"<Step {self.name} {self.get_config()}>"


_STEP_REGISTRY: dict[str, type[Step]] = {}


def register_step(step_cls: type[Step]) -> type[Step]:
    if step_cls.__name__ in _STEP_REGISTRY and _STEP_REGISTRY[step_cls.__name__] is not step_cls:
        raise ValueError(f"step 名 {step_cls.__name__!r} 已被占用")
    _STEP_REGISTRY[step_cls.__name__] = step_cls
    return step_cls


def step_names() -> tuple[str, ...]:
    return tuple(sorted(_STEP_REGISTRY))


@register_step
class IdentityStep(Step):
    name = "identity"

    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        return schema


@register_step
class DeltaToAbsoluteStep(Step):
    """相邻差分 → 绝对。第一拍需要 ``obs.state`` 作为种子，之后靠累积。"""

    name = "delta_to_absolute"

    def __init__(self) -> None:
        self._last: np.ndarray | None = None

    def reset(self) -> None:
        self._last = None

    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        return schema.with_semantics(Semantics.ABSOLUTE)

    def __call__(self, packet: ActionPacket, obs: Observation | None = None) -> ActionPacket:
        values = np.asarray(packet.values, dtype=np.float64)
        if self._last is None:
            if obs is None:
                raise SchemaError(f"{self.name}: 第一拍必须带观测以确定绝对起点（当前 obs=None）")
            if obs.state.shape[0] != values.shape[0]:
                raise SchemaError(
                    f"{self.name}: 观测维度({obs.state.shape[0]}) 与动作维度({values.shape[0]}) 不一致，"
                    "delta 语义要求一一对应"
                )
            base = np.asarray(obs.state, dtype=np.float64)
        else:
            base = self._last
        absolute = base + values
        self._last = absolute.copy()
        return ActionPacket(
            values=absolute,
            schema=self.transform_schema(packet.schema),
            t_predict=packet.t_predict,
            t_target=packet.t_target,
            source=packet.source,
            chunk=packet.chunk,
            clock_domain=packet.clock_domain,
            meta=packet.meta,
        )


@register_step
class RelativeToAbsoluteStep(Step):
    """相对"预测时刻状态"的偏移 → 绝对。无跨拍状态，因此可重放。"""

    name = "relative_to_absolute"

    def transform_schema(self, schema: ActionSchema) -> ActionSchema:
        return schema.with_semantics(Semantics.ABSOLUTE)

    def __call__(self, packet: ActionPacket, obs: Observation | None = None) -> ActionPacket:
        if obs is None:
            raise SchemaError(f"{self.name}: relative 语义需要观测作为参考点")
        if obs.state.shape[0] != packet.values.shape[0]:
            raise SchemaError(
                f"{self.name}: 观测维度({obs.state.shape[0]}) 与动作维度({packet.values.shape[0]}) 不一致"
            )
        return ActionPacket(
            values=np.asarray(obs.state, dtype=np.float64) + packet.values,
            schema=self.transform_schema(packet.schema),
            t_predict=packet.t_predict,
            t_target=packet.t_target,
            source=packet.source,
            chunk=packet.chunk,
            clock_domain=packet.clock_domain,
            meta=packet.meta,
        )


def _describe_first_mismatch(expected: ActionSchema, actual: ActionSchema) -> str:
    if expected.ndim != actual.ndim:
        return f"维度数不同：期望 {expected.ndim}，实际 {actual.ndim}"
    for i, (e, a) in enumerate(zip(expected.dims, actual.dims)):
        if e.name != a.name:
            return f"第 {i} 维名字不同：期望 {e.name!r}，实际 {a.name!r}"
        if e.kind is not a.kind:
            return f"{e.name}: kind 期望 {e.kind.value}，实际 {a.kind.value}"
        if e.unit != a.unit:
            return f"{e.name}: 单位期望 {e.unit!r}，实际 {a.unit!r}"
    if expected.space is not actual.space:
        return f"空间不同：期望 {expected.space.value}，实际 {actual.space.value}"
    if expected.frame != actual.frame:
        return f"frame 不同：期望 {expected.frame!r}，实际 {actual.frame!r}"
    if expected.semantics is not actual.semantics:
        return f"语义不同：期望 {expected.semantics.value}，实际 {actual.semantics.value}（需要显式转换 step）"
    return "未知差异（control_period 不参与兼容性判断）"


class Pipeline:
    """有序 step 链 + 构造期 schema 校验 + 可序列化。"""

    def __init__(self, steps: Sequence[Step] = (), name: str = "pipeline") -> None:
        self.steps: tuple[Step, ...] = tuple(steps)
        self.name = name

    def adapt(self, schema: ActionSchema) -> ActionSchema:
        current = schema
        for step in self.steps:
            current = step.transform_schema(current)
        return current

    def validate(self, source: ActionSchema, target: ActionSchema) -> ActionSchema:
        """构造期断言：source 经本管线后能否直接投放到 target。"""
        adapted = self.adapt(source)
        if not adapted.compatible(target):
            raise SchemaError(
                f"管线 {self.name!r} 无法把源 schema 转换成目标 schema：\n"
                f"  源   : {source.describe()}\n"
                f"  目标 : {target.describe()}\n"
                f"  实际 : {adapted.describe()}\n"
                f"  原因 : {_describe_first_mismatch(target, adapted)}\n"
                f"  步骤 : {[s.name for s in self.steps]}"
            )
        return adapted

    def __call__(self, packet: ActionPacket, obs: Observation | None = None) -> ActionPacket:
        current = packet
        for step in self.steps:
            current = step(current, obs)
            if not isinstance(current, ActionPacket):
                raise SchemaError(f"{step.name}: step 必须返回 ActionPacket，收到 {type(current).__name__}")
        return current

    def reset(self) -> None:
        for step in self.steps:
            step.reset()

    def get_config(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "steps": [{"step": type(s).__name__, "name": s.name, "config": s.get_config()} for s in self.steps],
        }

    def __len__(self) -> int:
        return len(self.steps)

    def __repr__(self) -> str:
        return f"<Pipeline {self.name} steps={[s.name for s in self.steps]}>"


def step_from_config(entry: Mapping[str, Any]) -> Step:
    cls_name = entry.get("step")
    if cls_name not in _STEP_REGISTRY:
        raise SchemaError(f"未注册的 step {cls_name!r}；已注册：{step_names()}")
    return _STEP_REGISTRY[cls_name]()


def pipeline_from_config(config: Mapping[str, Any]) -> Pipeline:
    return Pipeline(
        steps=[step_from_config(entry) for entry in config.get("steps", [])],
        name=config.get("name", "pipeline"),
    )
