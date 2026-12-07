"""部署级（控制环）契约测试模板。

前面三个模板测"组件对不对"，这一层测"串起来之后行为对不对"：
一拍一个动作、接管无跳变、下游故障当拍停、记录的是生效值、告警不阻断。
把 ``build_stack`` 换成你们的真实装配（sink + source + pipeline）。
"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink, LoopbackConfig, LoopbackPolicy, loopback_schema
from dcpolicy.hooks import SafetyHook
from dcpolicy.runtime import ControlLoop, ControlMode, MemoryRecorder, SourceArbiter
from dcpolicy.source import ModelSource

pytestmark = pytest.mark.contract

DIM = 3


def build_stack() -> tuple[ControlLoop, FakeSink, SourceArbiter, MemoryRecorder, FakeClock]:
    """TODO: 换成你们的真实装配（真实 sink + 真实 source + 真实 pipeline）。"""
    clock = FakeClock()
    schema = loopback_schema(dim=DIM)
    sink = FakeSink(schema, clock=clock)
    policy = LoopbackPolicy(LoopbackConfig(dim=DIM, chunk_size=4, n_action_steps=2, step=1.0))
    source = ModelSource(policy, clock=clock)
    arbiter = SourceArbiter(policy=source, clock=clock)
    recorder = MemoryRecorder()
    return ControlLoop(sink, arbiter, clock=clock, recorder=recorder), sink, arbiter, recorder, clock


def test_one_tick_produces_one_action() -> None:
    loop, sink, _, recorder, _ = build_stack()
    loop.run(4, advance=1 / 30)
    assert len(recorder.ticks) == 4
    assert sink.stats()["sent"] == 4


def test_recorded_applied_comes_from_the_sink_not_the_policy() -> None:
    loop, _, _, recorder, _ = build_stack()
    loop.run(2, advance=1 / 30)
    tick = recorder.ticks[-1]
    assert tick.requested is not None and tick.applied is not None
    np.testing.assert_allclose(tick.applied.applied, tick.requested.values)


def test_downstream_fault_stops_dispatch_within_one_tick() -> None:
    """下游说"停"时，这一拍就不得再下发（安全语义）。"""
    loop, sink, _, _, _ = build_stack()
    sink.stop()
    result = loop.tick()
    assert result.dropped == "stopped"
    assert sink.stats()["sent"] == 0
    assert loop.tick().mode is ControlMode.HOLD


def test_takeover_does_not_jump() -> None:
    """策略 → 遥操接管：第一拍必须等于机器人当前状态（prime 对齐）。"""
    pytest.skip("模板占位：把遥操 source 接进 build_stack 后打开这条")


class WarnAll(SafetyHook):
    name = "warn-all"

    def check_observation(self, obs) -> tuple[str, ...]:
        return ("observation suspicious",)

    def check_action(self, packet) -> tuple[str, ...]:
        return ("action suspicious",)


def test_guard_warns_but_never_blocks() -> None:
    clock = FakeClock()
    schema = loopback_schema(dim=DIM)
    sink = FakeSink(schema, clock=clock)
    policy = LoopbackPolicy(LoopbackConfig(dim=DIM, chunk_size=4, n_action_steps=2))
    arbiter = SourceArbiter(policy=ModelSource(policy, clock=clock), clock=clock)
    loop = ControlLoop(sink, arbiter, clock=clock, guard=WarnAll())
    result = loop.tick()
    assert len(result.warnings) == 2
    assert result.applied is not None and not result.applied.rejected


@pytest.mark.hardware
@pytest.mark.skip(reason="硬件用例：真机接管/急停联锁（模板占位）")
def test_real_robot_estop_path() -> None:
    raise AssertionError("unreachable")
