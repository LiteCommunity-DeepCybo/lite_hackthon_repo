"""契约测试的最小支撑件：一个参考策略、一个记录型 sink、一个假遥操设备。

它们是**测试替身**，不是产品代码；放在 conformance 包里而不是核心包，是为了让
"核心只有抽象" 这条规则可被检查（见 tests/test_architecture.py）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Sequence

import numpy as np

from ..clock import Clock
from ..policy.base import (
    ObservationBatch,
    Policy,
    PolicyCapabilities,
    PolicyConfig,
    ResetScope,
    register_policy,
    register_policy_config,
)
from ..schema import ActionSchema, AxisKind, Dim, ObservationSchema
from ..source.base import ActionSource, SourceCapabilities
from ..sink.base import CommandSink
from ..types import ActionChunk, ActionPacket, AppliedAction, Observation, SourceRef


# --- schema 构造 ------------------------------------------------------------
def loopback_schema(dim: int = 16, dt: float = 1.0 / 30.0) -> ActionSchema:
    return ActionSchema(
        dims=tuple(Dim(f"j{i}") for i in range(dim)),
        frame="joints",
        control_period=dt,
        group="loopback",
    )


def observation_schema_for(action_schema: ActionSchema) -> ObservationSchema:
    """默认假设"观测状态与动作同维同名"（关节位置就是如此）。"""
    return ObservationSchema(state_dims=action_schema.dims, frame=action_schema.frame)


def make_obs(
    schema: ActionSchema,
    t_capture: float,
    *,
    state: np.ndarray | None = None,
    clock_domain: str = "test",
    obs_schema: ObservationSchema | None = None,
) -> Observation:
    sch = obs_schema or observation_schema_for(schema)
    values = np.zeros(sch.ndim, dtype=np.float64) if state is None else np.asarray(state, dtype=np.float64)
    return Observation(state=values, schema=sch, t_capture=t_capture, clock_domain=clock_domain)


# --- 参考策略 ---------------------------------------------------------------
@register_policy_config
@dataclass(frozen=True)
class LoopbackConfig(PolicyConfig):
    type: str = "loopback"
    chunk_size: int = 8
    n_action_steps: int = 4
    dim: int = 16
    step: float = 0.01
    version: str = "loopback-0"


@register_policy
class LoopbackPolicy(Policy):
    """每拍在观测状态上前进 ``step``；``_phase`` 让 reset 语义可被测试断言。"""

    name = "loopback"
    config_class = LoopbackConfig

    def __init__(self, config: LoopbackConfig | None = None, schema: ActionSchema | None = None) -> None:
        config = config or LoopbackConfig()
        super().__init__(config)
        self._schema = schema or loopback_schema(config.dim)
        self._phase = 0
        self._predict_count = 0

    @property
    def action_schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> PolicyCapabilities:
        return PolicyCapabilities(
            chunk_size=self.config.chunk_size,
            n_action_steps=self.config.n_action_steps,
            requires_history=(0,),
        )

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        if scope in (ResetScope.EPISODE, ResetScope.SESSION):
            self._phase = 0
            self._predict_count = 0

    def predict(self, obs: ObservationBatch) -> ActionChunk:
        dim = self._schema.ndim
        if obs.state is None:
            base = np.zeros(dim, dtype=np.float64)
        elif obs.state.shape[0] != dim:
            from ..errors import ContractError

            raise ContractError(f"loopback 期望 {dim} 维状态，收到 {obs.state.shape[0]}")
        else:
            base = np.asarray(obs.state, dtype=np.float64)

        steps = self._phase + np.arange(self.config.chunk_size, dtype=np.float64)
        values = base[None, :] + steps[:, None] * float(self.config.step)
        self._phase += 1
        self._predict_count += 1
        return ActionChunk(
            values=values,
            schema=self._schema,
            dt=self._schema.control_period,
            t_predict=float(obs.t_capture),
            source=self.source_ref(),
            chunk_id=self._predict_count,
        )

    def source_ref(self) -> SourceRef:
        return SourceRef(kind="model", name=self.name, version=self.config.version)


# --- 记录型 sink ------------------------------------------------------------
class FakeSink(CommandSink):
    """不碰硬件：完美跟踪 + 注入故障 + 全量记录（不做任何夹取）。"""

    def __init__(
        self,
        schema: ActionSchema,
        *,
        clock: Clock,
        obs_schema: ObservationSchema | None = None,
        state: np.ndarray | None = None,
        perfect_tracking: bool = True,
        fail_after: int | None = None,
        ready: bool = True,
    ) -> None:
        self._schema = schema
        self._clock = clock
        self._obs_schema = obs_schema or observation_schema_for(schema)
        self._state = (
            np.zeros(schema.ndim, dtype=np.float64) if state is None else np.asarray(state, dtype=np.float64)
        )
        if self._state.shape != (schema.ndim,):
            raise ValueError(f"初始状态应为 ({schema.ndim},)，收到 {self._state.shape}")
        self._perfect_tracking = perfect_tracking
        self._fail_after = fail_after
        self._ready = ready
        self._sent = 0
        self._holds = 0
        self._stopped = False
        self.history: list[AppliedAction] = []
        self.hold_count = 0

    @property
    def schema(self) -> ActionSchema:
        return self._schema

    def send(self, packet: ActionPacket) -> AppliedAction:
        now = self._clock.now()
        if self._stopped:
            applied = AppliedAction.rejected_packet(packet, "stopped", now)
        elif not self._ready:
            applied = AppliedAction.rejected_packet(packet, "not_ready", now)
        elif self._fail_after is not None and self._sent >= self._fail_after:
            applied = AppliedAction.rejected_packet(packet, "injected_failure", now)
        else:
            values = np.asarray(packet.values, dtype=np.float64)
            applied = AppliedAction(
                requested=packet.values,
                applied=values,
                schema=self._schema,
                t_applied=now,
            )
            self._sent += 1
            if self._perfect_tracking:
                self._state = values.copy()
        self.history.append(applied)
        return applied

    def hold(self) -> None:
        self._holds += 1
        self.hold_count += 1

    def stop(self) -> None:
        self._stopped = True

    def read(self) -> Observation | None:
        return Observation(
            state=self._state.copy(),
            schema=self._obs_schema,
            t_capture=self._clock.now(),
            clock_domain=self._clock.domain,
        )

    def stats(self) -> dict[str, Any]:
        return {"sent": self._sent, "holds": self._holds, "stopped": self._stopped}

    @property
    def state(self) -> np.ndarray:
        return self._state.copy()

    def set_ready(self, ready: bool) -> None:
        self._ready = ready


# --- 假遥操设备 -------------------------------------------------------------
class FakeTeleopDevice:
    def __init__(self, values: Mapping[str, float] | None = None, name: str = "fake-leader") -> None:
        self._name = name
        self._values = dict(values or {})
        self._connected = True
        self.feedback: list[dict[str, float]] = []
        self.closed = False

    @property
    def name(self) -> str:
        return self._name

    @property
    def is_connected(self) -> bool:
        return self._connected

    def set(self, **values: float) -> None:
        self._values.update({k: float(v) for k, v in values.items()})

    def read(self) -> dict[str, float]:
        return dict(self._values)

    def send_feedback(self, payload: Mapping[str, float]) -> None:
        self.feedback.append(dict(payload))

    def close(self) -> None:
        self.closed = True


# --- 回放源（开发/回归用）---------------------------------------------------
class ReplaySource(ActionSource):
    def __init__(
        self,
        actions: Iterable[Sequence[float]] | ActionChunk,
        schema: ActionSchema,
        *,
        clock: Clock,
        loop: bool = False,
        name: str = "replay",
    ) -> None:
        values = (
            np.asarray(actions.values, dtype=np.float64)
            if isinstance(actions, ActionChunk)
            else np.asarray(list(actions), dtype=np.float64)
        )
        if values.ndim != 2 or values.shape[1] != schema.ndim:
            from ..errors import ContractError

            raise ContractError(f"回放数据应为 (N, {schema.ndim})，收到 {values.shape}")
        self._values = values
        self._schema = schema
        self._clock = clock
        self._loop = loop
        self._name = name
        self._cursor = 0
        self._played = 0

    @property
    def schema(self) -> ActionSchema:
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(chunked=False, requires_observation=False)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._cursor = 0

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        if self._cursor >= len(self._values):
            if not self._loop:
                return None
            self._cursor = 0
        values = self._values[self._cursor]
        self._cursor += 1
        self._played += 1
        return ActionPacket(
            values=values,
            schema=self._schema,
            t_predict=now,
            source=SourceRef(kind="replay", name=self._name),
            clock_domain=self._clock.domain,
        )

    def stats(self) -> Mapping[str, Any]:
        return {"played": self._played, "cursor": self._cursor, "total": len(self._values)}
