"""遥操侧的统一源：主从臂 / VR 手柄 / 键盘，都是 ``ActionSource``。

统一的关键不在"设备基类"，而在两点：
1. ``adapter``：设备原始读数 → 规范顺序的物理量（主从臂是直映射，VR 是位姿增量积分）。
2. ``on_applied``：sink 真正下发之后回调，主从臂用来做重力补偿/力反馈，VR 用来做触觉。

因此"模型输出"与"遥操输出"在调度层完全同构：都是一拍一个 ``ActionPacket``。
"""

from __future__ import annotations

import abc
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Protocol

import numpy as np

from ..clock import Clock
from ..errors import ContractError
from ..policy.base import ResetScope
from ..schema import ActionSchema
from ..types import ActionPacket, AppliedAction, Observation, SourceRef
from .base import ActionSource, SourceCapabilities


class TeleopDevice(Protocol):
    """被适配的硬件；刻意只要求三个动作，便于在 CI 里用假设备替换。"""

    @property
    def name(self) -> str: ...

    @property
    def is_connected(self) -> bool: ...

    def read(self) -> Mapping[str, float]:
        """读一帧原始值（设备单位，键是设备自己的名字）。"""

    def send_feedback(self, payload: Mapping[str, float]) -> None:
        """上行反馈（力/触觉/振动）。无此能力的设备可以是空实现。"""

    def close(self) -> None: ...


class TeleopAdapter(abc.ABC):
    """原始读数 → 规范顺序物理量。"""

    name: str = "adapter"

    @abc.abstractmethod
    def __call__(self, raw: Mapping[str, float], last: np.ndarray | None) -> np.ndarray: ...

    def seed(self, obs: Observation | None, schema: ActionSchema) -> None:
        """切入对齐：从当前机器人状态开始，避免接管瞬间跳变。"""

    def align(self, obs: Observation | None, raw: Mapping[str, float], schema: ActionSchema) -> np.ndarray | None:
        """返回接管偏置：``期望起点 - 当前读数``。绝对式设备（主从臂）用它做到无跳变接管。"""
        return None

    def reset(self) -> None: ...


@dataclass
class DirectJointAdapter(TeleopAdapter):
    """主从臂：设备键 = schema 维度名，直映射（可带 scale/offset 标定）。"""

    keys: tuple[str, ...] | None = None
    scale: float = 1.0
    offset: float = 0.0
    name: str = "direct_joint"

    def __call__(self, raw: Mapping[str, float], last: np.ndarray | None) -> np.ndarray:
        keys = self.keys
        if keys is None:
            raise ContractError("DirectJointAdapter 需要 keys（或由 TeleopSource 用 schema 名补齐）")
        missing = [k for k in keys if k not in raw]
        if missing:
            raise ContractError(f"遥操设备缺少读数：{missing}；实际提供 {sorted(raw)}")
        return np.array([raw[k] for k in keys], dtype=np.float64) * self.scale + self.offset

    def align(self, obs: Observation | None, raw: Mapping[str, float], schema: ActionSchema) -> np.ndarray | None:
        """主从臂接管：偏置 = 机器人当前关节角 - 领航臂当前读数。"""
        if obs is None or obs.state.shape[0] != schema.ndim:
            return None
        return np.asarray(obs.state, dtype=np.float64) - self(raw, None)


@dataclass
class PoseDeltaAdapter(TeleopAdapter):
    """VR/手柄：读位姿增量，积分成绝对位姿目标（6 维或 7 维）。

    ``seed`` 用当前机器人状态（需先经 FK 转成 EE 位姿，见 DESIGN.md 的管线组合）作为起点，
    因此从策略接管到遥操不会跳。产物是 ``CARTESIAN/ABSOLUTE``，
    后续必须在管线里挂 ``IKSolveStep`` 才能投给关节控制器。
    """

    dims: int = 6
    deadband: float = 0.0
    name: str = "pose_delta"
    _target: np.ndarray | None = field(default=None, init=False, repr=False)

    def seed(self, obs: Observation | None, schema: ActionSchema) -> None:
        if obs is None:
            return
        state = np.asarray(obs.state, dtype=np.float64)
        if state.shape[0] >= self.dims:
            self._target = state[: self.dims].copy()

    def reset(self) -> None:
        self._target = None

    def __call__(self, raw: Mapping[str, float], last: np.ndarray | None) -> np.ndarray:
        keys = ("dx", "dy", "dz", "drx", "dry", "drz")[: self.dims]
        missing = [k for k in keys if k not in raw]
        if missing:
            raise ContractError(f"位姿设备缺少读数：{missing}；实际提供 {sorted(raw)}")
        delta = np.array([raw[k] for k in keys], dtype=np.float64)
        delta[np.abs(delta) < self.deadband] = 0.0
        if self._target is None:
            self._target = np.zeros(self.dims, dtype=np.float64)
        self._target = self._target + delta
        return self._target.copy()


class TeleopSource(ActionSource):
    """把任意遥操设备适配成 ``ActionSource``。"""

    def __init__(
        self,
        device: TeleopDevice,
        schema: ActionSchema,
        *,
        adapter: TeleopAdapter | None = None,
        clock: Clock,
        feedback: Callable[[AppliedAction], Mapping[str, float]] | None = None,
        require_connection: bool = True,
    ) -> None:
        self._device = device
        self._schema = schema
        self._clock = clock
        self._feedback = feedback
        self._require_connection = require_connection
        if adapter is None:
            adapter = DirectJointAdapter(keys=schema.names)
        if isinstance(adapter, DirectJointAdapter) and adapter.keys is None:
            adapter.keys = schema.names
        self._adapter = adapter
        self._offset: np.ndarray | None = None
        self._last: np.ndarray | None = None
        self._reads = 0
        self._feedback_sent = 0
        self.name = getattr(device, "name", "teleop")

    # --- ActionSource ---------------------------------------------------
    @property
    def schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(
            chunked=False,
            requires_observation=False,  # 纯遥操录制不需要相机；要做观测记录时由 loop 决定
            has_feedback=self._feedback is not None,
            rate_hz=None,
        )

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._adapter.reset()
        self._offset = None
        self._last = None

    def prime(self, obs: Observation | None) -> None:
        """接管对齐：设备绝对读数加一个偏置，使第一拍等于机器人当前状态。"""
        self._adapter.seed(obs, self._schema)
        raw: Mapping[str, float] = self._device.read() if self._device.is_connected else {}
        self._offset = self._adapter.align(obs, raw, self._schema) if raw else None
        if obs is not None and obs.state.shape[0] == self._schema.ndim:
            self._last = np.asarray(obs.state, dtype=np.float64).copy()

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        if self._require_connection and not self._device.is_connected:
            return None
        raw = self._device.read()
        values = np.asarray(self._adapter(raw, self._last), dtype=np.float64)
        if self._offset is not None:
            values = values + self._offset
        if values.shape[0] != self._schema.ndim:
            raise ContractError(
                f"遥操适配器产出 {values.shape[0]} 维，schema 需要 {self._schema.ndim} 维"
            )
        self._reads += 1
        self._last = values
        return ActionPacket(
            values=values,
            schema=self._schema,
            t_predict=now,
            t_target=None,
            source=SourceRef(kind="teleop", name=self.name, version=self._adapter.name),
            chunk=None,
            clock_domain=self._clock.domain,
            meta={"device": self.name, "adapter": self._adapter.name},
        )

    def on_applied(self, applied: AppliedAction) -> None:
        if self._feedback is None or applied.rejected:
            return
        payload = self._feedback(applied)
        self._device.send_feedback(payload)
        self._feedback_sent += 1

    def close(self) -> None:
        self._device.close()

    def stats(self) -> Mapping[str, Any]:
        return {"reads": self._reads, "feedback_sent": self._feedback_sent}
