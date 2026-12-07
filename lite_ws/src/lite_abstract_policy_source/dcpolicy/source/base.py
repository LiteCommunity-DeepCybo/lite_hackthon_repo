"""L2：统一的决策源基类 —— 模型与遥操在这里被真正统一。

契约极其小：

    poll(obs, now) -> ActionPacket | None

* 一拍至多一个动作；返回 ``None`` 表示"这一拍没有可执行动作"，由调度侧保持位置。
* ``ActionPacket`` 自带 schema 与时间戳，因此源与源之间不需要类型判断。
* ``on_applied`` 是统一的上行通道：模型侧可以记账延迟，遥操侧用它做力反馈，
  这正是"模型输出"与"遥操输出"除了产动作之外唯一还需要对齐的东西。

为什么 ``poll`` 不返回 ``ActionChunk``：chunk 是**模型的内部表示**，队列、插值、
超龄丢弃属于 ``ModelSource``；对调度层来说它和主从臂一样，都是"每拍给一个动作"。
"""

from __future__ import annotations

import abc
from dataclasses import dataclass
from typing import Any, Mapping

from ..schema import ActionSchema
from ..types import ActionPacket, AppliedAction, Observation, SinkFeedback
from ..policy.base import ResetScope


@dataclass(frozen=True)
class SourceCapabilities:
    """调度层需要知道的、关于这个源的一切。"""

    chunked: bool = False  # 是否按块产出（影响插值与超龄策略）
    requires_observation: bool = True  # False 时遥操运行可以完全跳过相机采集
    has_feedback: bool = False  # 是否有上行反馈通道（力反馈 / 领航臂重力补偿）
    rate_hz: float | None = None  # 设备自身采样率，用于诊断

    def __post_init__(self) -> None:
        if self.rate_hz is not None and self.rate_hz <= 0:
            raise ValueError(f"rate_hz 必须为正，收到 {self.rate_hz!r}")


class ActionSource(abc.ABC):
    """模型 / 遥操 / 脚本 / 回放的统一接口。"""

    name: str = "source"

    # --- 契约 -----------------------------------------------------------
    @property
    @abc.abstractmethod
    def schema(self) -> ActionSchema:
        """本源产出的动作契约。调度侧用它和 sink 的契约做启动期校验。"""

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities()

    @abc.abstractmethod
    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        """复位。必须幂等，并清掉所有跨拍状态。"""

    @abc.abstractmethod
    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        """产出下一拍动作；``None`` = 本拍无动作。"""

    # --- 可选钩子 -------------------------------------------------------
    def prime(self, obs: Observation | None) -> None:
        """切入前的对齐（遥操从当前位置接管、模型预热）。默认无操作。"""

    def on_applied(self, applied: AppliedAction) -> None:
        """sink 真的下发之后回调（逐帧、同步）。模型侧记账、遥操触觉都挂这里。"""

    def on_feedback(self, feedback: SinkFeedback) -> None:
        """下游状态回调（低频、异步）。遥操可以拿 ``residuals`` 做"目标+残差"迭代逼近。"""

    def close(self) -> None:
        """释放设备/线程。必须幂等。"""

    def stats(self) -> Mapping[str, Any]:
        """诊断信息，进日志或 /diagnostics。"""
        return {}

    # --- 便利 -----------------------------------------------------------
    def __enter__(self) -> ActionSource:
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<{type(self).__name__} name={self.name} {self.schema.describe()}>"
