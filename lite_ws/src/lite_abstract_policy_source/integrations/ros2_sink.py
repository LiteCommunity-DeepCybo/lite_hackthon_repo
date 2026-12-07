"""通用 ROS2 出口模板（依赖注入，不 import rclpy）。

这样 CI 里能用假回调跑完整契约测试。真实部署只需把 ``publish`` 接到话题上：

    sink = Ros2CommandSink(schema, clock=..., obs_schema=obs_schema,
                           publish=lambda values: pub.publish(to_msg(values)),
                           read_state=lambda: latest_joint_state,
                           hold_fn=..., stop_fn=...)
"""

from __future__ import annotations

from typing import Any, Callable, Mapping

import numpy as np

from dcpolicy.clock import Clock
from dcpolicy.schema import ActionSchema, ObservationSchema
from dcpolicy.sink.base import CommandSink
from dcpolicy.types import ActionPacket, AppliedAction, Observation


class Ros2CommandSink(CommandSink):
    name = "ros2"

    def __init__(
        self,
        schema: ActionSchema,
        *,
        clock: Clock,
        obs_schema: ObservationSchema,
        publish: Callable[[Mapping[str, float]], None],
        read_state: Callable[[], np.ndarray | None],
        hold_fn: Callable[[], None] | None = None,
        stop_fn: Callable[[], None] | None = None,
        ready: Callable[[], bool] | None = None,
    ) -> None:
        self._schema = schema
        self._clock = clock
        self._obs_schema = obs_schema
        self._publish = publish
        self._read_state = read_state
        self._hold_fn = hold_fn
        self._stop_fn = stop_fn
        self._ready = ready or (lambda: True)
        self._sent = 0
        self._holds = 0
        self._rejected = 0
        self._stopped = False

    @property
    def schema(self) -> ActionSchema:
        return self._schema

    def send(self, packet: ActionPacket) -> AppliedAction:
        now = self._clock.now()
        if self._stopped:
            self._rejected += 1
            return AppliedAction.rejected_packet(packet, "stopped", now)
        if not self._ready():
            self._rejected += 1
            return AppliedAction.rejected_packet(packet, "not_ready", now)
        # 名字 → 值：topic 只认名字，顺序由 schema 决定，二者不会漂移。
        self._publish({name: float(v) for name, v in zip(packet.schema.names, packet.values)})
        self._sent += 1
        return AppliedAction(
            requested=packet.values,
            applied=packet.values,
            schema=packet.schema,
            t_applied=now,
        )

    def hold(self) -> None:
        self._holds += 1
        if self._hold_fn is not None:
            self._hold_fn()

    def stop(self) -> None:
        self._stopped = True
        if self._stop_fn is not None:
            self._stop_fn()

    def read(self) -> Observation | None:
        state = self._read_state()
        if state is None:
            return None
        state = np.asarray(state, dtype=np.float64)
        if state.shape != (self._obs_schema.ndim,):
            raise ValueError(
                f"关节反馈维度 {state.shape} 与观测契约 ({self._obs_schema.ndim},) 不符"
            )
        return Observation(
            state=state,
            schema=self._obs_schema,
            t_capture=self._clock.now(),
            clock_domain=self._clock.domain,
        )

    def stats(self) -> dict[str, Any]:
        return {"sent": self._sent, "holds": self._holds, "rejected": self._rejected}
