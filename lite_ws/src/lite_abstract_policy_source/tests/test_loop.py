"""控制环：一拍的定义、记录生效值、接管、断流、告警钩子。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink, FakeTeleopDevice, LoopbackConfig, LoopbackPolicy, loopback_schema
from dcpolicy.errors import ContractError
from dcpolicy.hooks import SafetyHook
from dcpolicy.pipeline import IdentityStep, Pipeline
from dcpolicy.policy import ResetScope
from dcpolicy.runtime import ControlLoop, ControlMode, MemoryRecorder, SourceArbiter
from dcpolicy.schema import ActionSchema, Dim
from dcpolicy.source import ActionSource, ModelSource, TeleopSource
from dcpolicy.types import ActionPacket, AppliedAction, Observation, SourceRef


def build_loop(
    step: float = 0.5,
    dim: int = 3,
    with_teleop: bool = False,
    pipeline=None,
    guard=None,
    sink=None,
):
    clock = FakeClock()
    schema = loopback_schema(dim=dim)
    sink = sink or FakeSink(schema, clock=clock)
    policy = LoopbackPolicy(LoopbackConfig(chunk_size=4, n_action_steps=2, dim=dim, step=step))
    model = ModelSource(policy, clock=clock)
    device = None
    teleop_source = None
    if with_teleop:
        device = FakeTeleopDevice({f"j{i}": 0.0 for i in range(dim)})
        teleop_source = TeleopSource(device, sink.schema, clock=clock)
    arbiter = SourceArbiter(policy=model, teleop=teleop_source, clock=clock, hold_ticks=2)
    recorder = MemoryRecorder()
    loop = ControlLoop(sink, arbiter, clock=clock, pipeline=pipeline, recorder=recorder, guard=guard)
    return loop, sink, arbiter, recorder, clock, device


def test_loop_runs_and_records_every_tick() -> None:
    loop, sink, _, recorder, _, _ = build_loop()
    results = loop.run(6, advance=1 / 30)
    assert len(results) == 6 == len(recorder)
    assert all(r.mode is ControlMode.POLICY for r in results)
    assert all(r.applied is not None for r in results)
    assert sink.stats()["sent"] == 6
    assert results[0].obs_age is not None and results[0].obs_age >= 0
    assert all(r.warnings == () for r in results)


def test_recording_uses_the_value_the_sink_actually_applied() -> None:
    """sink 改了值（例如下游做了整形）时，记录必须是生效值而不是请求值。"""

    class HalvingSink(FakeSink):
        def send(self, packet: ActionPacket) -> AppliedAction:
            halved = packet.values / 2.0
            applied = AppliedAction(
                requested=packet.values,
                applied=halved,
                schema=self.schema,
                t_applied=self._clock.now(),
            )
            self.history.append(applied)
            self._state = halved.copy()
            return applied

    clock = FakeClock()
    schema = loopback_schema(dim=2)
    sink = HalvingSink(schema, clock=clock)
    loop, _, _, recorder, _, _ = build_loop(dim=2, sink=sink)
    loop.run(2, advance=1 / 30)
    second = recorder.ticks[1]
    assert second.requested is not None and second.applied is not None
    np.testing.assert_allclose(second.applied.applied, second.requested.values / 2.0)
    assert not np.allclose(second.requested.values, second.applied.applied)


def test_teleop_takeover_is_bumpless() -> None:
    loop, sink, arbiter, _, clock, device = build_loop(step=2.0, dim=3, with_teleop=True)
    loop.run(2, advance=1 / 30)
    state_before = sink.state.copy()
    assert state_before[0] == pytest.approx(2.0)

    arbiter.request(ControlMode.TELEOP)
    result = loop.tick()
    assert result.mode is ControlMode.TELEOP
    np.testing.assert_allclose(result.applied.applied, state_before, atol=1e-12)

    device.set(j0=0.2)
    clock.advance(1 / 30)
    moved = loop.tick()
    assert moved.applied.applied[0] == pytest.approx(state_before[0] + 0.2, abs=1e-9)


def test_sink_rejection_surfaces_and_latches_hold() -> None:
    loop, sink, _, _, _, _ = build_loop()
    loop.run(1, advance=1 / 30)
    sink.stop()
    rejected = loop.tick()
    assert rejected.dropped == "stopped"
    assert rejected.applied is not None and rejected.applied.rejected
    following = loop.tick()
    assert following.mode is ControlMode.HOLD
    assert following.dropped == "no_action"
    assert sink.hold_count >= 1


class StaleSource(ActionSource):
    """下发"十秒前算出来的"动作，验证控制环的超龄兜底。"""

    name = "stale"

    def __init__(self, schema: ActionSchema) -> None:
        self._schema = schema

    @property
    def schema(self) -> ActionSchema:
        return self._schema

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        return None

    def poll(self, obs: Observation | None, now: float) -> ActionPacket:
        return ActionPacket(
            values=np.zeros(self._schema.ndim),
            schema=self._schema,
            t_predict=now - 10.0,
            source=SourceRef("scripted", self.name),
        )


def test_stale_non_chunked_action_is_rejected() -> None:
    clock = FakeClock()
    schema = loopback_schema(dim=2)
    sink = FakeSink(schema, clock=clock)
    arbiter = SourceArbiter(policy=StaleSource(schema), clock=clock)
    loop = ControlLoop(sink, arbiter, clock=clock, max_stale_frames=6)
    result = loop.tick()
    assert result.dropped == "stale"
    assert result.applied is None


def test_startup_contract_check_rejects_incompatible_sink() -> None:
    clock = FakeClock()
    model = ModelSource(LoopbackPolicy(LoopbackConfig(dim=4)), clock=clock)
    sink = FakeSink(loopback_schema(dim=5), clock=clock)
    with pytest.raises(ContractError, match="不兼容"):
        ControlLoop(sink, SourceArbiter(policy=model, clock=clock), clock=clock)


def test_startup_accepts_pipeline_bridge() -> None:
    loop, _, _, _, _, _ = build_loop(pipeline=Pipeline([IdentityStep()]))
    assert loop.tick().applied is not None


class WarnEverything(SafetyHook):
    name = "warn-everything"

    def __init__(self) -> None:
        self.observations = 0
        self.actions = 0

    def check_observation(self, obs: Observation) -> tuple[str, ...]:
        self.observations += 1
        return ("observation: 可疑",)

    def check_action(self, packet: ActionPacket) -> tuple[str, ...]:
        self.actions += 1
        return ("action: 可疑",)


def test_guard_only_warns_and_never_blocks() -> None:
    """评审结论：策略层只告警、不夹取、不拒动。"""
    guard = WarnEverything()
    loop, sink, _, _, _, _ = build_loop(guard=guard)
    result = loop.tick()
    assert "observation: 可疑" in result.warnings and "action: 可疑" in result.warnings
    assert result.applied is not None and not result.applied.rejected, "告警不得阻止下发"
    np.testing.assert_allclose(result.applied.applied, result.requested.values)
    assert guard.observations == 1 and guard.actions == 1


def test_reset_between_episodes_flushes_policy_queue() -> None:
    loop, _, arbiter, _, _, _ = build_loop()
    loop.run(1, advance=1 / 30)
    source = arbiter.source_for(ControlMode.POLICY)
    source.reset(ResetScope.EPISODE)
    assert source.stats()["queued"] == 0
