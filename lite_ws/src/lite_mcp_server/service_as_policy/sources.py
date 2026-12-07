"""把 ``MotionSession`` 包成 ``dcpolicy.ActionSource``：每拍一个 ``ActionPacket``。

两个源对应两种下游模式（位姿 / 关节），由 ``AgentRuntime`` 按 session.mode 选路；
没 arm、或不是当前模式时 ``poll`` 返回 ``None``（控制环这一拍保持）。
"""

from __future__ import annotations

from dcpolicy.clock import Clock
from dcpolicy.policy import ResetScope
from dcpolicy.schema import ActionSchema
from dcpolicy.source import ActionSource, SourceCapabilities
from dcpolicy.types import ActionPacket, Observation, SourceRef

from .session import MotionSession


class _AgentSource(ActionSource):
    def __init__(self, session: MotionSession, clock: Clock, *, name: str) -> None:
        self._session = session
        self._clock = clock
        self.name = name

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(chunked=False, requires_observation=False, has_feedback=False)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        return None

    def _packet(self, values, schema: ActionSchema, now: float, meta: dict) -> ActionPacket:
        return ActionPacket(
            values=values,
            schema=schema,
            t_predict=now,
            source=SourceRef(kind="agent", name=self.name, version="mcp-v0"),
            clock_domain=self._clock.domain,
            meta=meta,
        )


class AgentPoseSource(_AgentSource):
    """位姿模式：14 维（双臂 x,y,z,q），meta 里带夹爪。"""

    def __init__(self, session: MotionSession, clock: Clock) -> None:
        super().__init__(session, clock, name="agent-pose")

    @property
    def schema(self) -> ActionSchema:
        return self._session.pose_schema

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        values = self._session.step_pose(now)
        if values is None:
            return None
        return self._packet(values, self.schema, now, self._session.pose_meta())


class AgentJointSource(_AgentSource):
    """关节模式：16 维（臂 rad + 夹爪 m），夹爪已在向量里。"""

    def __init__(self, session: MotionSession, clock: Clock) -> None:
        super().__init__(session, clock, name="agent-joints")

    @property
    def schema(self) -> ActionSchema:
        return self._session.joint_schema

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        values = self._session.step_joints(now)
        if values is None:
            return None
        return self._packet(values, self.schema, now, {})
