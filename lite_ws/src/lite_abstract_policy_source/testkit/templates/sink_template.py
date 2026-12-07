"""CommandSink 契约测试模板（执行出口）。

重点不是"命令有没有过去"，而是**返回的 AppliedAction 是不是真正生效的值**，
以及拒绝路径是不是显式（不抛异常打断控制环）。
"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import SinkConformance, observation_schema_for
from dcpolicy.schema import ActionSchema, Dim
from dcpolicy.sink import CommandSink
from dcpolicy.types import ActionPacket, AppliedAction, Observation, SinkFeedback, SourceRef

pytestmark = pytest.mark.contract

SCHEMA = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)), control_period=1 / 30)


class DummySink(CommandSink):
    """把"下发"换成你的总线/话题；这里只记录。"""

    name = "dummy-sink"

    def __init__(self, clock: FakeClock) -> None:
        self._clock = clock
        self.published: list[ActionPacket] = []
        self._stopped = False

    @property
    def schema(self) -> ActionSchema:
        return SCHEMA

    def send(self, packet: ActionPacket) -> AppliedAction:
        now = self._clock.now()
        if self._stopped:
            return AppliedAction.rejected_packet(packet, "stopped", now)
        # TODO: 换成真实下发；返回你实际写进总线的值
        self.published.append(packet)
        return AppliedAction(
            requested=packet.values,
            applied=packet.values,
            schema=packet.schema,
            t_applied=now,
        )

    def hold(self) -> None:
        self.published.append(
            ActionPacket(values=np.zeros(SCHEMA.ndim), schema=SCHEMA, t_predict=self._clock.now())
        )

    def stop(self) -> None:
        self._stopped = True

    def read(self) -> Observation | None:
        return Observation(
            state=np.zeros(SCHEMA.ndim),
            schema=observation_schema_for(SCHEMA),
            t_capture=self._clock.now(),
            clock_domain=self._clock.domain,
        )


@pytest.fixture()
def env() -> tuple[DummySink, FakeClock]:
    clock = FakeClock()
    return DummySink(clock), clock


class TestDummySinkContract(SinkConformance):
    def make_sink(self):
        clock = FakeClock()
        return DummySink(clock), clock


# ── 实现特有 ────────────────────────────────────────────────────────────────


def packet(values=None) -> ActionPacket:
    return ActionPacket(
        values=np.zeros(SCHEMA.ndim) if values is None else np.asarray(values, dtype=float),
        schema=SCHEMA,
        t_predict=0.0,
        source=SourceRef("scripted", "test"),
    )


def test_send_returns_exactly_what_was_written(env) -> None:
    sink, _ = env
    applied = sink.send(packet([0.1, 0.2, 0.3, 0.4]))
    np.testing.assert_allclose(applied.applied, [0.1, 0.2, 0.3, 0.4])
    np.testing.assert_allclose(sink.published[-1].values, applied.applied)


def test_stop_is_terminal(env) -> None:
    sink, _ = env
    sink.stop()
    sink.stop()
    assert sink.send(packet()).dropped == "stopped"


def test_poll_feedback_returns_none_without_source(env) -> None:
    sink, _ = env
    assert sink.poll_feedback() is None, "没有反馈通道时必须返回 None，而不是阻塞"


@pytest.mark.hardware
@pytest.mark.skip(reason="硬件用例：断开总线后 send 必须返回 dropped 而不是抛异常（模板占位）")
def test_send_after_bus_loss_is_rejected_not_raised(env) -> None:
    raise AssertionError("unreachable")
