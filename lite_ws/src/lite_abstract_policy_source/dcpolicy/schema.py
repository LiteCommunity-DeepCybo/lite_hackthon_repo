"""L0：动作/观测的**语义**契约（不含任何安全/限幅语义）。

本层只回答四个问题：这条动作流有哪几维、每维是什么物理量、什么单位、什么空间/语义。
**故意不含 lower/upper**：限幅属于串联最后一层的安全设计，不是策略生成层的核心关切。
需要"越界告警"的团队通过 :mod:`dcpolicy.hooks` 的接口挂自己的实现（只告警、不夹取）。
单位一律 SI：rad / m / N / N·m；夹爪用米，不用 [0,1] 归一化。
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from enum import Enum
from typing import Any, Mapping

DEFAULT_CONTROL_PERIOD = 1.0 / 30.0  # 30 Hz：与典型策略层上下行数据流一致


class AxisKind(str, Enum):
    """一个维度的物理含义。"""

    POSITION = "position"
    VELOCITY = "velocity"
    EFFORT = "effort"
    GRIPPER = "gripper"
    POSE = "pose"


class ActionSpace(str, Enum):
    JOINT = "joint"
    CARTESIAN = "cartesian"


class Semantics(str, Enum):
    """动作值的参考系语义（UMI 术语）。转换只发生在 pipeline 的 step 里。"""

    ABSOLUTE = "absolute"
    RELATIVE = "relative"
    DELTA = "delta"


@dataclass(frozen=True)
class Dim:
    """一个维度的语义标识。"""

    name: str
    kind: AxisKind = AxisKind.POSITION
    unit: str = "rad"

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("Dim.name 必须是非空字符串")
        if not isinstance(self.kind, AxisKind):
            object.__setattr__(self, "kind", AxisKind(self.kind))
        if not isinstance(self.unit, str) or not self.unit.strip():
            raise ValueError(f"{self.name}: unit 必须是非空字符串（SI：rad / m / N / N·m / 1）")

    def to_dict(self) -> dict[str, Any]:
        return {"name": self.name, "kind": self.kind.value, "unit": self.unit}

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Dim:
        return cls(
            name=data["name"],
            kind=AxisKind(data.get("kind", AxisKind.POSITION.value)),
            unit=data.get("unit", "rad"),
        )


def _fingerprint(payload: Mapping[str, Any]) -> str:
    blob = json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()[:16]


@dataclass(frozen=True)
class ActionSchema:
    """一条动作流的完整语义契约。"""

    dims: tuple[Dim, ...]
    space: ActionSpace = ActionSpace.JOINT
    semantics: Semantics = Semantics.ABSOLUTE
    frame: str = "joints"
    control_period: float = DEFAULT_CONTROL_PERIOD
    group: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "dims", tuple(self.dims))
        if not self.dims:
            raise ValueError("ActionSchema 至少需要一个维度")
        if not isinstance(self.space, ActionSpace):
            object.__setattr__(self, "space", ActionSpace(self.space))
        if not isinstance(self.semantics, Semantics):
            object.__setattr__(self, "semantics", Semantics(self.semantics))
        if not isinstance(self.frame, str) or not self.frame.strip():
            raise ValueError("ActionSchema.frame 必须是非空字符串")
        if not (isinstance(self.control_period, (int, float)) and self.control_period > 0):
            raise ValueError(f"control_period 必须为正数，收到 {self.control_period!r}")
        names = [d.name for d in self.dims]
        if len(set(names)) != len(names):
            dupes = sorted({n for n in names if names.count(n) > 1})
            raise ValueError(f"维度名必须唯一，重复：{dupes}")

    # --- 结构访问 -------------------------------------------------------
    @property
    def ndim(self) -> int:
        return len(self.dims)

    @property
    def names(self) -> tuple[str, ...]:
        return tuple(d.name for d in self.dims)

    @property
    def kinds(self) -> tuple[AxisKind, ...]:
        return tuple(d.kind for d in self.dims)

    @property
    def units(self) -> tuple[str, ...]:
        return tuple(d.unit for d in self.dims)

    def index(self, name: str) -> int:
        for i, dim in enumerate(self.dims):
            if dim.name == name:
                return i
        raise KeyError(f"schema 中没有维度 {name!r}，可用：{list(self.names)}")

    def dim(self, name: str) -> Dim:
        return self.dims[self.index(name)]

    # --- 兼容性 ---------------------------------------------------------
    def same_wire(self, other: ActionSchema) -> bool:
        """数值可否无转换互换（不考虑语义/周期）。"""
        if not isinstance(other, ActionSchema):
            return False
        return (
            self.ndim == other.ndim
            and self.names == other.names
            and self.kinds == other.kinds
            and self.units == other.units
            and self.space is other.space
            and self.frame == other.frame
        )

    def compatible(self, other: ActionSchema) -> bool:
        """可否直接投放（无需任何转换 step）。"""
        return self.same_wire(other) and self.semantics is other.semantics

    def with_semantics(self, semantics: Semantics) -> ActionSchema:
        return ActionSchema(
            dims=self.dims,
            space=self.space,
            semantics=semantics,
            frame=self.frame,
            control_period=self.control_period,
            group=self.group,
        )

    # --- 序列化 ---------------------------------------------------------
    def to_dict(self) -> dict[str, Any]:
        return {
            "space": self.space.value,
            "semantics": self.semantics.value,
            "frame": self.frame,
            "control_period": self.control_period,
            "group": self.group,
            "dims": [d.to_dict() for d in self.dims],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ActionSchema:
        return cls(
            dims=tuple(Dim.from_dict(d) for d in data["dims"]),
            space=ActionSpace(data.get("space", ActionSpace.JOINT.value)),
            semantics=Semantics(data.get("semantics", Semantics.ABSOLUTE.value)),
            frame=data.get("frame", "joints"),
            control_period=float(data.get("control_period", DEFAULT_CONTROL_PERIOD)),
            group=data.get("group"),
        )

    def fingerprint(self) -> str:
        return _fingerprint(self.to_dict())

    def describe(self) -> str:
        head = (
            f"{self.space.value}/{self.semantics.value} frame={self.frame} "
            f"A={self.ndim} dt={self.control_period:g}s"
        )
        return head + " [" + ", ".join(f"{d.name}:{d.unit}" for d in self.dims) + "]"


@dataclass(frozen=True)
class CameraSpec:
    """相机契约：名字、分辨率、编码、TF frame。"""

    name: str
    height: int
    width: int
    channels: int = 3
    dtype: str = "uint8"
    encoding: str = "raw"
    frame_id: str = ""

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("CameraSpec.name 必须是非空字符串")
        for label in ("height", "width", "channels"):
            value = getattr(self, label)
            if not isinstance(value, int) or value <= 0:
                raise ValueError(f"{self.name}.{label} 必须是正整数，收到 {value!r}")
        if self.encoding not in {"raw", "jpeg", "png"}:
            raise ValueError(f"未知编码 {self.encoding!r}（raw/jpeg/png）")

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "height": self.height,
            "width": self.width,
            "channels": self.channels,
            "dtype": self.dtype,
            "encoding": self.encoding,
            "frame_id": self.frame_id,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> CameraSpec:
        return cls(
            name=data["name"],
            height=int(data["height"]),
            width=int(data["width"]),
            channels=int(data.get("channels", 3)),
            dtype=data.get("dtype", "uint8"),
            encoding=data.get("encoding", "raw"),
            frame_id=data.get("frame_id", ""),
        )


@dataclass(frozen=True)
class ObservationSchema:
    """观测契约：本体状态 + 相机（同样不含限幅）。"""

    state_dims: tuple[Dim, ...]
    cameras: tuple[CameraSpec, ...] = ()
    frame: str = "joints"

    def __post_init__(self) -> None:
        object.__setattr__(self, "state_dims", tuple(self.state_dims))
        object.__setattr__(self, "cameras", tuple(self.cameras))
        names = [d.name for d in self.state_dims]
        if len(set(names)) != len(names):
            raise ValueError("state_dims 名称必须唯一")
        cam_names = [c.name for c in self.cameras]
        if len(set(cam_names)) != len(cam_names):
            raise ValueError("相机名必须唯一")

    @property
    def ndim(self) -> int:
        return len(self.state_dims)

    @property
    def state_names(self) -> tuple[str, ...]:
        return tuple(d.name for d in self.state_dims)

    def compatible(self, other: ObservationSchema) -> bool:
        return (
            isinstance(other, ObservationSchema)
            and self.state_names == other.state_names
            and self.frame == other.frame
            and tuple(c.to_dict() for c in self.cameras) == tuple(c.to_dict() for c in other.cameras)
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame": self.frame,
            "state_dims": [d.to_dict() for d in self.state_dims],
            "cameras": [c.to_dict() for c in self.cameras],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ObservationSchema:
        return cls(
            state_dims=tuple(Dim.from_dict(d) for d in data.get("state_dims", [])),
            cameras=tuple(CameraSpec.from_dict(c) for c in data.get("cameras", [])),
            frame=data.get("frame", "joints"),
        )

    def fingerprint(self) -> str:
        return _fingerprint(self.to_dict())
