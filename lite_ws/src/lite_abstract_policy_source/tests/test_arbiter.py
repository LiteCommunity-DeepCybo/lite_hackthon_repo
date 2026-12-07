"""仲裁器：单写者、无跳变接管、断流保持。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.errors import ContractError
from dcpolicy.policy import ResetScope
from dcpolicy.conformance import loopback_schema
from dcpolicy.runtime import ControlMode, SourceArbiter
from dcpolicy.source import ActionSource, ModelSource, SourceCapabilities
from dcpolicy.types import ActionChunk, ActionPacket, AppliedAction, Observation, SourceRef


class SpySource(ActionSource):
    def __init__(self, schema, *, value: float = 0.0, produce: bool = True, name: str = "spy") -> None:
        self._schema = schema
        self._value = value
        self._produce = produce
        self.name = name
        self.polls = 0
        self.primes = 0
        self.resets: list[ResetScope] = []
        self.applied: list[AppliedAction] = []

    @property
    def schema(self):
        return self._schema

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(chunked=False, requires_observation=False)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self.resets.append(scope)

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        self.polls += 1
        if not self._produce:
            return None
        return ActionPacket(
            values=np.full(self._schema.ndim, self._value),
            schema=self._schema,
            t_predict=now,
            source=SourceRef("scripted", self.name),
        )

    def prime(self, obs: Observation | None) -> None:
        self.primes += 1

    def on_applied(self, applied: AppliedAction) -> None:
        self.applied.append(applied)


def build(hold_ticks: int = 2, none_tolerance: int = 1, produce_policy: bool = True):
    clock = FakeClock()
    schema = loopback_schema(dim=3)
    policy = SpySource(schema, value=1.0, produce=produce_policy, name="policy")
    teleop = SpySource(schema, value=0.0, name="teleop")
    arbiter = SourceArbiter(
        policy=policy,
        teleop=teleop,
        clock=clock,
        hold_ticks=hold_ticks,
        none_tolerance=none_tolerance,
    )
    return arbiter, policy, teleop, clock


def test_starts_in_requested_mode_and_emits_packet() -> None:
    arbiter, policy, _, clock = build()
    mode, packet = arbiter.pick(None, clock.now())
    assert mode is ControlMode.POLICY
    assert packet is not None and packet.source.name == "policy"
    assert policy.polls == 1


def test_switch_to_teleop_primes_and_drops_policy_queue() -> None:
    arbiter, policy, teleop, clock = build()
    arbiter.pick(None, clock.now())
    arbiter.request(ControlMode.TELEOP)
    assert ResetScope.QUEUE in policy.resets, "切走时必须丢掉策略残留动作"
    mode, packet = arbiter.pick(None, clock.now())
    assert mode is ControlMode.TELEOP
    assert packet is not None and packet.source.name == "teleop"
    assert teleop.primes == 1, "接管前必须 prime，否则手一碰机器人就跳"
    assert policy.polls == 1, "切到遥操后策略不应再被调用"


def test_switch_back_to_policy_holds_for_settle_ticks() -> None:
    arbiter, _, teleop, clock = build(hold_ticks=2)
    arbiter.pick(None, clock.now())
    arbiter.request(ControlMode.TELEOP)
    arbiter.pick(None, clock.now())
    arbiter.request(ControlMode.POLICY)

    modes = [arbiter.pick(None, clock.now())[0] for _ in range(3)]
    assert modes[0] is ControlMode.HOLD
    assert modes[1] is ControlMode.HOLD
    assert modes[2] is ControlMode.POLICY


def test_starvation_falls_back_to_hold() -> None:
    arbiter, policy, _, clock = build(none_tolerance=1, produce_policy=False)
    modes = [arbiter.pick(None, clock.now())[0] for _ in range(3)]
    assert modes[0] is ControlMode.POLICY  # 第一次还没超过容忍度
    assert modes[-1] is ControlMode.HOLD
    assert any(t.to is ControlMode.HOLD for t in arbiter.transitions)


def test_on_applied_is_forwarded_to_active_source_only() -> None:
    arbiter, policy, teleop, clock = build()
    _, packet = arbiter.pick(None, clock.now())
    assert packet is not None
    applied = AppliedAction(
        requested=packet.values,
        applied=packet.values,
        schema=packet.schema,
        t_applied=clock.now(),
    )
    arbiter.on_applied(applied)
    assert len(policy.applied) == 1 and not teleop.applied


def test_sink_stop_forces_hold() -> None:
    arbiter, _, _, clock = build()
    _, packet = arbiter.pick(None, clock.now())
    assert packet is not None
    arbiter.on_applied(AppliedAction.rejected_packet(packet, "stopped", clock.now()))
    mode, packet = arbiter.pick(None, clock.now())
    assert mode is ControlMode.HOLD and packet is None


def test_requesting_mode_without_source_raises() -> None:
    clock = FakeClock()
    schema = loopback_schema(dim=2)
    arbiter = SourceArbiter(policy=SpySource(schema), clock=clock)
    with pytest.raises(ContractError):
        arbiter.request(ControlMode.TELEOP)


def test_transitions_are_recorded() -> None:
    arbiter, _, _, clock = build()
    arbiter.pick(None, clock.now())
    arbiter.request(ControlMode.TELEOP)
    arbiter.pick(None, clock.now())
    assert [t.to for t in arbiter.transitions] == [ControlMode.POLICY, ControlMode.TELEOP]


def test_first_entry_does_not_flush_prefetched_chunk() -> None:
    """远端刚投递过来的块，不能在仲裁器首次进入 POLICY 时被丢掉。"""
    clock = FakeClock()
    schema = loopback_schema(dim=3)
    remote = ModelSource(None, clock=clock, schema=schema)
    remote.submit_chunk(
        ActionChunk(
            values=np.full((4, 3), 0.5),
            schema=schema,
            dt=0.02,
            t_predict=clock.now(),
            source=SourceRef("model", "remote"),
        )
    )
    arbiter = SourceArbiter(policy=remote, clock=clock)
    mode, packet = arbiter.pick(None, clock.now())
    assert mode is ControlMode.POLICY
    assert packet is not None, "首次进入把预取的动作块清掉了"


def test_set_source_swaps_the_source_behind_a_slot() -> None:
    """运行期换源：同一个槽（TELEOP）先给 agent 关节源，再换成策略源。"""
    clock = FakeClock()
    schema = loopback_schema(dim=3)
    agent = SpySource(schema, value=0.1, name="agent")
    policy_like = SpySource(schema, value=0.9, name="policy")
    arbiter = SourceArbiter(policy=SpySource(schema), teleop=agent, clock=clock)

    assert arbiter.requested is ControlMode.POLICY
    arbiter.request(ControlMode.TELEOP)
    _, packet = arbiter.pick(None, clock.now())
    assert packet is not None and packet.source.name == "agent"

    arbiter.set_source(ControlMode.TELEOP, policy_like)
    assert arbiter.mode is ControlMode.HOLD, "换源时先落 HOLD，避免新旧源混流"
    assert any(t.reason == "source_swap" for t in arbiter.transitions)
    clock.advance(0.1)
    mode, packet = arbiter.pick(None, clock.now())
    assert mode is ControlMode.TELEOP
    assert packet is not None and packet.source.name == "policy"


def test_set_source_is_idempotent_for_the_same_object() -> None:
    clock = FakeClock()
    schema = loopback_schema(dim=2)
    source = SpySource(schema)
    arbiter = SourceArbiter(policy=source, clock=clock)
    arbiter.pick(None, clock.now())
    transitions = len(arbiter.transitions)
    arbiter.set_source(ControlMode.POLICY, source)
    assert len(arbiter.transitions) == transitions
    assert arbiter.mode is ControlMode.POLICY


def test_set_source_rejects_hold_slot() -> None:
    clock = FakeClock()
    arbiter = SourceArbiter(policy=SpySource(loopback_schema(dim=2)), clock=clock)
    with pytest.raises(ContractError):
        arbiter.set_source(ControlMode.HOLD, SpySource(loopback_schema(dim=2)))
