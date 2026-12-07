"""L5：唯一的执行出口。

为什么 sink 必须返回 ``AppliedAction``
------------------------------------
LeRobot 的 rollout 记录的是"中间态 action_dict"，而 ``send_action`` 实际生效值被丢弃，
于是数据集不知道这一帧被限幅过。我们把"请求值 / 生效值 / 被夹的维度 / 是否被拒绝"
一起返回，记录侧一律记生效值，另一份记请求值。

为什么 sink 必须是单写者
------------------------
真机上策略与遥操如果同时下发，控制器会收到两条冲突命令。本层约定：**只有 sink 能发布**，
仲裁（谁能下发）在 ``SourceArbiter``，二者都由 ``ControlLoop`` 串起来。
"""

from __future__ import annotations

import abc
from typing import Any

from ..schema import ActionSchema
from ..types import ActionPacket, AppliedAction, Observation, SinkFeedback


class CommandSink(abc.ABC):
    """机器人侧的最终执行器。"""

    name: str = "sink"

    @property
    @abc.abstractmethod
    def schema(self) -> ActionSchema:
        """关节/执行器契约；启动时必须与 source 的产物兼容。"""

    def accepts(self, schema: ActionSchema) -> bool:
        """能否接受这种动作空间。默认只认自己声明的 schema。

        运控层的 ``MoveTarget.target_type`` 同时支持"关节目标"与"末端位姿"，
        所以 Lite 的 sink 会覆盖它，允许两种空间并存（策略给关节、VR 给位姿）。
        """
        return schema.compatible(self.schema)

    def poll_feedback(self) -> SinkFeedback | None:
        """非阻塞地取一次下游反馈；没有新消息时返回 ``None``。"""
        return None

    @abc.abstractmethod
    def send(self, packet: ActionPacket) -> AppliedAction:
        """下发一拍动作，返回真正生效的值（含限幅信息）。"""

    @abc.abstractmethod
    def hold(self) -> None:
        """保持当前位置（收到 None 时调用）。"""

    @abc.abstractmethod
    def stop(self) -> None:
        """急停/失能。必须幂等。"""

    @abc.abstractmethod
    def read(self) -> Observation | None:
        """读一拍观测；设备不可用时返回 None。"""

    def close(self) -> None:
        """释放资源；必须幂等。"""

    def on_enter(self) -> None:
        """控制环启动钩子（使能伺服、切控制模式）。"""

    def on_exit(self) -> None:
        """控制环退出钩子（禁用伺服、保持）。"""

    def stats(self) -> dict[str, Any]:
        return {}

    def __enter__(self) -> CommandSink:
        self.on_enter()
        return self

    def __exit__(self, *exc: Any) -> None:
        try:
            self.on_exit()
        finally:
            self.close()
