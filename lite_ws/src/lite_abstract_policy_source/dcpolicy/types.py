"""L1：跨层流动的值对象。

分层原则：schema 描述"是什么"，这里的对象描述"什么时候、从哪来、值是多少"。
所有 producer（模型 / 遥操 / 脚本 / 回放）都产出 ``ActionPacket``，
所有 consumer（sink）只接受 ``ActionPacket``，并且返回 ``AppliedAction``。

时间约定（跨进程时必须严格遵守）
--------------------------------
``t_predict``  生产侧单调时钟上"这份动作被算出/被采到"的时刻。
``t_target``   消费侧时钟上"应当被执行"的时刻。**由调度侧（ControlLoop）盖章**，
               在 wire 上恒为 ``None``：生产侧的时钟域与消费侧不同，跨进程直接传时间点
               是错的，传"第几个 + dt"才安全。
``clock_domain`` 该时间戳所属的时钟域（"control" / "policy-host" / "teleop-box"）。
异常与单调性由 conformance 套件断言，而不是靠 Code Review。
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, Iterator, Mapping

import numpy as np

from .schema import ActionSchema, ObservationSchema


def _frozen(mapping: Mapping[str, Any] | None) -> Mapping[str, Any]:
    return MappingProxyType(dict(mapping or {}))


def _vector(values: Any, ndim: int, label: str) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float64)
    if arr.ndim != 1:
        raise ValueError(f"{label} 必须是一维向量，收到 shape={arr.shape}")
    if arr.shape[0] != ndim:
        raise ValueError(f"{label} 长度 {arr.shape[0]} 与 schema 维度 {ndim} 不符")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{label} 含 NaN/Inf：{arr}")
    arr = arr.copy()
    arr.setflags(write=False)
    return arr


@dataclass(frozen=True)
class SourceRef:
    """动作的来源标识，进数据集与日志，用于复盘"这一帧是谁给的"。"""

    kind: str  # model | teleop | scripted | replay
    name: str
    version: str = ""
    fingerprint: str = ""

    def __post_init__(self) -> None:
        # kind 故意不做白名单：它是扩展点（model/teleop/hil/scripted/…由使用方定义）
        if not isinstance(self.kind, str) or not self.kind.strip():
            raise ValueError("SourceRef.kind 必须是非空字符串")
        if not self.name.strip():
            raise ValueError("SourceRef.name 必须是非空字符串")

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "name": self.name,
            "version": self.version,
            "fingerprint": self.fingerprint,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> SourceRef:
        return cls(
            kind=data.get("kind", "unknown"),
            name=data.get("name", "unknown"),
            version=data.get("version", ""),
            fingerprint=data.get("fingerprint", ""),
        )


@dataclass(frozen=True)
class ChunkRef:
    """该动作属于哪一块、块内第几个。RTC / DAgger / 复盘都靠它对齐。"""

    chunk_id: int
    index: int
    length: int

    def __post_init__(self) -> None:
        if self.length <= 0:
            raise ValueError("ChunkRef.length 必须为正")
        if not 0 <= self.index < self.length:
            raise ValueError(f"ChunkRef.index={self.index} 越界（length={self.length}）")

    def to_dict(self) -> dict[str, int]:
        return {"chunk_id": self.chunk_id, "index": self.index, "length": self.length}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ChunkRef:
        return cls(chunk_id=int(data["chunk_id"]), index=int(data["index"]), length=int(data["length"]))


@dataclass(frozen=True)
class ActionPacket:
    """一拍动作：规范顺序的一维向量 + 契约 + 时间 + 来源。"""

    values: np.ndarray
    schema: ActionSchema
    t_predict: float
    t_target: float | None = None
    source: SourceRef = SourceRef("unknown", "unknown")
    chunk: ChunkRef | None = None
    clock_domain: str = "control"
    meta: Mapping[str, Any] = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self) -> None:
        if not isinstance(self.schema, ActionSchema):
            raise TypeError(f"schema 必须是 ActionSchema，收到 {type(self.schema).__name__}")
        object.__setattr__(self, "values", _vector(self.values, self.schema.ndim, "ActionPacket.values"))
        if not isinstance(self.t_predict, (int, float)):
            raise TypeError(f"t_predict 必须是数字，收到 {type(self.t_predict).__name__}")
        if self.t_target is not None and not isinstance(self.t_target, (int, float)):
            raise TypeError("t_target 必须是数字或 None")
        if not isinstance(self.source, SourceRef):
            raise TypeError("source 必须是 SourceRef")
        if self.chunk is not None and not isinstance(self.chunk, ChunkRef):
            raise TypeError("chunk 必须是 ChunkRef 或 None")
        object.__setattr__(self, "meta", _frozen(self.meta))

    # --- 时间 -----------------------------------------------------------
    def age(self, now: float) -> float:
        return float(now) - self.t_predict

    def is_stale(self, now: float, max_age: float) -> bool:
        return self.age(now) > max_age

    def with_target(self, t_target: float) -> ActionPacket:
        return replace(self, t_target=float(t_target))

    def with_schema(self, schema: ActionSchema) -> ActionPacket:
        return replace(self, schema=schema)

    def with_meta(self, **extra: Any) -> ActionPacket:
        merged = dict(self.meta)
        merged.update(extra)
        return replace(self, meta=merged)

    # --- 视图 -----------------------------------------------------------
    def as_dict(self) -> dict[str, float]:
        """人读/ROS2 下发用；数值仍是 float，顺序丢失但名字保留。"""
        return {name: float(v) for name, v in zip(self.schema.names, self.values)}

    def to_dict(self) -> dict[str, Any]:
        return {
            "values": self.values.tolist(),
            "schema": self.schema.to_dict(),
            "t_predict": self.t_predict,
            "t_target": self.t_target,
            "source": self.source.to_dict(),
            "chunk": self.chunk.to_dict() if self.chunk is not None else None,
            "clock_domain": self.clock_domain,
            "meta": dict(self.meta),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ActionPacket:
        chunk = data.get("chunk")
        return cls(
            values=np.asarray(data["values"], dtype=np.float64),
            schema=ActionSchema.from_dict(data["schema"]),
            t_predict=float(data["t_predict"]),
            t_target=float(data["t_target"]) if data.get("t_target") is not None else None,
            source=SourceRef.from_dict(data["source"]),
            chunk=ChunkRef.from_dict(chunk) if chunk is not None else None,
            clock_domain=data.get("clock_domain", "control"),
            meta=data.get("meta", {}),
        )


@dataclass(frozen=True)
class ActionChunk:
    """一次预测产出的动作块：``values[i]`` 对应相对时刻 ``t_predict + i * dt``。"""

    values: np.ndarray
    schema: ActionSchema
    dt: float
    t_predict: float
    source: SourceRef
    chunk_id: int = 0
    clock_domain: str = "control"
    meta: Mapping[str, Any] = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self) -> None:
        arr = np.asarray(self.values, dtype=np.float64)
        if arr.ndim != 2:
            raise ValueError(f"ActionChunk.values 必须是 (H, A)，收到 shape={arr.shape}")
        if arr.shape[1] != self.schema.ndim:
            raise ValueError(f"ActionChunk 列数 {arr.shape[1]} 与 schema 维度 {self.schema.ndim} 不符")
        if not np.all(np.isfinite(arr)):
            raise ValueError("ActionChunk 含 NaN/Inf")
        if not (isinstance(self.dt, (int, float)) and self.dt > 0):
            raise ValueError(f"dt 必须为正数，收到 {self.dt!r}")
        arr = arr.copy()
        arr.setflags(write=False)
        object.__setattr__(self, "values", arr)
        object.__setattr__(self, "meta", _frozen(self.meta))

    def __len__(self) -> int:
        return int(self.values.shape[0])

    def packets(self) -> Iterator[ActionPacket]:
        """拆成逐拍的 packet；``t_target`` 留空，由调度侧盖章。"""
        horizon = len(self)
        for i in range(horizon):
            yield ActionPacket(
                values=self.values[i],
                schema=self.schema,
                t_predict=self.t_predict,
                t_target=None,
                source=self.source,
                chunk=ChunkRef(chunk_id=self.chunk_id, index=i, length=horizon),
                clock_domain=self.clock_domain,
                meta=self.meta,
            )

    def slice(self, start: int, stop: int | None = None) -> ActionChunk:
        return replace(self, values=self.values[start:stop])

    def to_dict(self) -> dict[str, Any]:
        return {
            "values": self.values.tolist(),
            "schema": self.schema.to_dict(),
            "dt": self.dt,
            "t_predict": self.t_predict,
            "source": self.source.to_dict(),
            "chunk_id": self.chunk_id,
            "clock_domain": self.clock_domain,
            "meta": dict(self.meta),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ActionChunk:
        return cls(
            values=np.asarray(data["values"], dtype=np.float64),
            schema=ActionSchema.from_dict(data["schema"]),
            dt=float(data["dt"]),
            t_predict=float(data["t_predict"]),
            source=SourceRef.from_dict(data["source"]),
            chunk_id=int(data.get("chunk_id", 0)),
            clock_domain=data.get("clock_domain", "control"),
            meta=data.get("meta", {}),
        )


@dataclass(frozen=True)
class AppliedAction:
    """sink 真正生效的动作。**记录必须是这一份，而不是请求值。**"""

    requested: np.ndarray
    applied: np.ndarray
    schema: ActionSchema
    t_applied: float
    clamped: tuple[int, ...] = ()
    dropped: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "requested", _vector(self.requested, self.schema.ndim, "requested"))
        object.__setattr__(self, "applied", _vector(self.applied, self.schema.ndim, "applied"))
        object.__setattr__(self, "clamped", tuple(int(i) for i in self.clamped))

    @property
    def rejected(self) -> bool:
        return self.dropped is not None

    @property
    def was_clamped(self) -> bool:
        return bool(self.clamped)

    @property
    def names_clamped(self) -> tuple[str, ...]:
        return tuple(self.schema.names[i] for i in self.clamped)

    def to_dict(self) -> dict[str, Any]:
        return {
            "requested": self.requested.tolist(),
            "applied": self.applied.tolist(),
            "t_applied": self.t_applied,
            "clamped": list(self.clamped),
            "dropped": self.dropped,
        }

    @classmethod
    def rejected_packet(cls, packet: ActionPacket, reason: str, t_applied: float) -> AppliedAction:
        return cls(
            requested=packet.values,
            applied=packet.values,
            schema=packet.schema,
            t_applied=t_applied,
            clamped=(),
            dropped=reason,
        )


@dataclass(frozen=True)
class Observation:
    """一拍观测：本体状态 + 相机 + 采集时刻。"""

    state: np.ndarray
    schema: ObservationSchema
    t_capture: float
    images: Mapping[str, np.ndarray] = field(default_factory=dict, repr=False, compare=False)
    clock_domain: str = "control"
    meta: Mapping[str, Any] = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self) -> None:
        arr = np.asarray(self.state, dtype=np.float64)
        if arr.ndim != 1 or arr.shape[0] != self.schema.ndim:
            raise ValueError(f"Observation.state 应为 ({self.schema.ndim},)，收到 {arr.shape}")
        arr = arr.copy()
        arr.setflags(write=False)
        object.__setattr__(self, "state", arr)
        images = {}
        expected = {c.name: c for c in self.schema.cameras}
        for name, frame in dict(self.images or {}).items():
            if name not in expected:
                raise ValueError(f"观测里的相机 {name!r} 不在 ObservationSchema 中：{list(expected)}")
            frame = np.asarray(frame)
            cam = expected[name]
            want = (cam.height, cam.width, cam.channels)
            if frame.shape != want:
                raise ValueError(f"相机 {name} 形状应为 {want}，收到 {frame.shape}")
            images[name] = frame
        object.__setattr__(self, "images", MappingProxyType(images))
        object.__setattr__(self, "meta", _frozen(self.meta))

    def state_dict(self) -> dict[str, float]:
        return {name: float(v) for name, v in zip(self.schema.state_names, self.state)}

    def to_dict(self) -> dict[str, Any]:
        import base64

        return {
            "state": self.state.tolist(),
            "schema": self.schema.to_dict(),
            "t_capture": self.t_capture,
            "clock_domain": self.clock_domain,
            "images": {
                name: {
                    "dtype": str(frame.dtype),
                    "shape": list(frame.shape),
                    "data": base64.b64encode(frame.tobytes()).decode("ascii"),
                }
                for name, frame in self.images.items()
            },
            "meta": dict(self.meta),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Observation:
        import base64

        schema = ObservationSchema.from_dict(data["schema"])
        images = {}
        for name, blob in (data.get("images") or {}).items():
            buf = base64.b64decode(blob["data"])
            images[name] = np.frombuffer(buf, dtype=np.dtype(blob["dtype"])).reshape(blob["shape"]).copy()
        return cls(
            state=np.asarray(data["state"], dtype=np.float64),
            schema=schema,
            t_capture=float(data["t_capture"]),
            images=images,
            clock_domain=data.get("clock_domain", "control"),
            meta=data.get("meta", {}),
        )


@dataclass(frozen=True)
class SinkFeedback:
    """下游执行层的**异步低频**反馈（Lite 是 ``MoveStatus``，默认 20 Hz）。

    与 :class:`AppliedAction` 的分工：
    * ``AppliedAction`` = "这一帧我发出去了/我在本地夹了什么"，同步、逐帧；
    * ``SinkFeedback``  = "下游到底接受了没有、IK 解出来没有、桥还给不给我权限"，
      异步、低频，**它才是权威**。

    上游必须据此判断三件事：命令是否被接受（``authorized``/``state``）、
    IK 是否打满（``saturated_joints``/``residuals``）、限位/超时是否在累计
    （``counters``）。
    """

    t_received: float
    state: str = "unknown"
    detail: str = ""
    authorized: bool = True
    active_source: str = ""
    saturated_joints: tuple[str, ...] = ()
    residuals: Mapping[str, tuple[float, float]] = field(default_factory=dict, repr=False, compare=False)
    counters: Mapping[str, int] = field(default_factory=dict, repr=False, compare=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "saturated_joints", tuple(self.saturated_joints))
        object.__setattr__(self, "residuals", _frozen(self.residuals))
        object.__setattr__(self, "counters", _frozen(self.counters))

    @property
    def should_hold(self) -> bool:
        """下游明确说了"别发了"：故障、被抢占、没有授权。"""
        return (not self.authorized) or self.state in {"FAULT", "ERROR", "SUSPENDED"}

    def to_dict(self) -> dict[str, Any]:
        return {
            "t_received": self.t_received,
            "state": self.state,
            "detail": self.detail,
            "authorized": self.authorized,
            "active_source": self.active_source,
            "saturated_joints": list(self.saturated_joints),
            "residuals": {k: list(v) for k, v in self.residuals.items()},
            "counters": dict(self.counters),
        }


@dataclass(frozen=True)
class ObservationBatch:
    """模型真正吃的输入。故意不是 ``dict[str, Tensor]``：契约要有名字。"""

    state: np.ndarray | None
    images: Mapping[str, np.ndarray]
    language: str | None
    t_capture: float

    @classmethod
    def from_observation(
        cls,
        obs: Observation,
        *,
        language: str | None = None,
        image_renames: Mapping[str, str] | None = None,
        include_images: bool = True,
    ) -> ObservationBatch:
        renames = dict(image_renames or {})
        images = {}
        if include_images:
            for name, frame in obs.images.items():
                images[renames.get(name, name)] = frame
        return cls(state=obs.state, images=images, language=language, t_capture=obs.t_capture)
