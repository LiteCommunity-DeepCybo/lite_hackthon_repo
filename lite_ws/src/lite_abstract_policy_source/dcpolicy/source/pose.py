"""末端位姿类遥操源的一般抽象（ArucoUMI、VR 等共用）。

这类源的共同点只有三件事，所以它们值得一个共享基类而不是各写一遍：

1. 一拍拿到**双臂末端位姿**（m + 单位四元数），拿不到就是 ``None``；
2. 位姿**过龄**（该更新却没更新：手松开了、跟踪丢了、设备断流）就当没有；
3. 绝不拿旧位姿顶替 —— 遥控设备"保持上一帧"会把人的手固定在一个旧位置上。

具体设备只需要实现 :class:`PoseProvider`（TF2 查询 / topic 订阅 / 假数据）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Protocol, Sequence

import numpy as np

from ..clock import Clock
from ..errors import ContractError
from ..policy.base import ResetScope
from ..schema import DEFAULT_CONTROL_PERIOD, ActionSchema, ActionSpace, AxisKind, Dim, Semantics
from ..types import ActionPacket, Observation, SourceRef
from .base import ActionSource, SourceCapabilities

ARMS: tuple[str, ...] = ("left", "right")
POSE_FIELDS: tuple[str, ...] = ("x", "y", "z", "qx", "qy", "qz", "qw")
QUATERNION_TOL = 1e-3  # 与下游 MoveTarget 的校验容差一致


@dataclass(frozen=True)
class ArmTipPose:
    """单臂末端位姿采样。

    ``age_s`` 必须是**同一时钟域**内算好的年龄（ROS 侧用 node clock 算），
    这里不做跨时钟比较 —— 与抽象层"跨进程不传绝对时刻"一致。
    """

    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]  # x, y, z, w
    age_s: float | None = None
    tracked: bool = True

    def __post_init__(self) -> None:
        if len(self.position) != 3 or len(self.orientation) != 4:
            raise ContractError("position 需要 3 个分量、orientation 需要四元数 4 个分量")
        values = (*self.position, *self.orientation)
        if not all(math.isfinite(v) for v in values):
            raise ContractError(f"位姿含 NaN/Inf：{values}")
        norm = math.sqrt(sum(q * q for q in self.orientation))
        if abs(norm - 1.0) > QUATERNION_TOL:
            # 下游会整帧拒绝，这里提前炸（不静默归一化）
            raise ContractError(f"四元数模 {norm:.6f} 偏离 1 超过 {QUATERNION_TOL}")

    def as_values(self) -> tuple[float, ...]:
        return (*self.position, *self.orientation)


class PoseProvider(Protocol):
    """返回双臂末端位姿；拿不到就返回 ``None``。"""

    def sample(self) -> Mapping[str, ArmTipPose] | None: ...


def pose_schema(
    *,
    frame: str = "world_root",
    arms: Sequence[str] = ARMS,
    control_period: float = DEFAULT_CONTROL_PERIOD,
) -> ActionSchema:
    """双臂位姿契约：每臂 ``x,y,z,qx,qy,qz,qw``，CARTESIAN / ABSOLUTE。"""
    dims: list[Dim] = []
    for arm in arms:
        for field in POSE_FIELDS:
            dims.append(
                Dim(f"{arm}_{field}", kind=AxisKind.POSE, unit="m" if field in {"x", "y", "z"} else "1")
            )
    return ActionSchema(
        dims=tuple(dims),
        space=ActionSpace.CARTESIAN,
        semantics=Semantics.ABSOLUTE,
        frame=frame,
        control_period=control_period,
        group="ee",
    )


class PoseTeleopSource(ActionSource):
    """双臂末端位姿 → ``ActionPacket``。

    失败语义（与遥操设备"跟不到就不动"一致）：

    * 缺臂 / `tracked=False` / 过龄 → 返回 ``None``（这一拍不动）；
    * ``require_both_arms=False`` 时才允许单臂丢跟踪、另一臂继续（用该臂最近一次
      有效位姿），仍然要求该臂至少有过一次有效值。
    """

    def __init__(
        self,
        provider: PoseProvider,
        *,
        clock: Clock,
        schema: ActionSchema | None = None,
        frame: str = "world_root",
        max_age_s: float | None = None,
        require_both_arms: bool = True,
        name: str = "pose-teleop",
        version: str = "",
    ) -> None:
        self._provider = provider
        self._clock = clock
        self._schema = schema or pose_schema(frame=frame)
        self._max_age_s = max_age_s
        self._require_both_arms = require_both_arms
        self.name = name
        self._version = version
        self._arms = self._arms_from_schema()
        self._last: dict[str, np.ndarray] = {}
        self._ticks = 0
        self._emitted = 0
        self._missing = 0
        self._untracked = 0
        self._stale = 0

    # --- ActionSource ---------------------------------------------------
    @property
    def schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(chunked=False, requires_observation=False, has_feedback=False)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._last.clear()

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        self._ticks += 1
        sample = self._provider.sample()
        if not sample:
            self._missing += 1
            return None
        unknown = set(sample) - set(self._arms)
        if unknown:
            raise ContractError(f"provider 返回了契约之外的臂 {sorted(unknown)}；契约臂={self._arms}")

        for arm in self._arms:
            pose = sample.get(arm)
            if pose is not None and not isinstance(pose, ArmTipPose):
                raise ContractError(f"臂 {arm}: provider 必须返回 ArmTipPose，收到 {type(pose).__name__}")
            if pose is None:
                self._missing += 1
                if self._degrade(arm):
                    return None
                continue
            if not pose.tracked:
                self._untracked += 1
                if self._degrade(arm):
                    return None
                continue
            if self._max_age_s is not None and pose.age_s is not None and pose.age_s > self._max_age_s:
                self._stale += 1
                if self._degrade(arm):
                    return None
                continue
            self._last[arm] = np.asarray(pose.as_values(), dtype=np.float64)

        if len(self._last) != len(self._arms):  # 单臂模式下还没有过完整一帧
            self._missing += 1
            return None

        values = np.concatenate([self._last[arm] for arm in self._arms])
        if values.shape[0] != self._schema.ndim:
            raise ContractError(
                f"{len(self._arms)} 条臂拼出 {values.shape[0]} 维，与 schema {self._schema.ndim} 维不符"
            )
        self._emitted += 1
        return ActionPacket(
            values=values,
            schema=self._schema,
            t_predict=now,
            source=SourceRef(kind="teleop", name=self.name, version=self._version),
            clock_domain=self._clock.domain,
            meta={"arms": self._arms},
        )

    def stats(self) -> Mapping[str, Any]:
        return {
            "ticks": self._ticks,
            "emitted": self._emitted,
            "missing": self._missing,
            "untracked": self._untracked,
            "stale": self._stale,
        }

    # --- 内部 -----------------------------------------------------------
    def _degrade(self, arm: str) -> bool:
        """该臂这拍不可用时：``True`` 表示整帧放弃。"""
        if self._require_both_arms:
            return True
        return arm not in self._last

    def _arms_from_schema(self) -> tuple[str, ...]:
        arms: list[str] = []
        for dim in self._schema.dims:
            arm, _, field = dim.name.partition("_")
            if not arm or not field:
                raise ContractError(f"维度名 {dim.name!r} 不是 <arm>_<field> 形式")
            if arm not in arms:
                arms.append(arm)
        if len(self._schema.dims) != len(arms) * len(POSE_FIELDS):
            raise ContractError(f"位姿契约应为每条臂 {len(POSE_FIELDS)} 维")
        return tuple(arms)
