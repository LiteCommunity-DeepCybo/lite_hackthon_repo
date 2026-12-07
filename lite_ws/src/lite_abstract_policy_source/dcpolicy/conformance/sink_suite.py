"""``CommandSink`` 契约套件：任何执行出口都必须如实报告"真正生效的值"。"""

from __future__ import annotations

import numpy as np
import pytest

from ..clock import FakeClock
from ..sink.base import CommandSink
from ..types import ActionPacket, SourceRef


class SinkConformance:
    # 继承本套件的实现，其全部断言自动带 contract 标记
    pytestmark = pytest.mark.contract

    def make_sink(self) -> tuple[CommandSink, FakeClock]:
        raise NotImplementedError

    @pytest.fixture()
    def env(self) -> tuple[CommandSink, FakeClock]:
        return self.make_sink()

    def _packet(self, sink: CommandSink, values: np.ndarray, now: float) -> ActionPacket:
        return ActionPacket(
            values=values,
            schema=sink.schema,
            t_predict=now,
            source=SourceRef("scripted", "conformance"),
        )

    def test_declares_schema(self, env: tuple[CommandSink, FakeClock]) -> None:
        sink, _ = env
        assert sink.schema.ndim > 0

    def test_send_returns_applied_with_matching_shape(self, env: tuple[CommandSink, FakeClock]) -> None:
        sink, clock = env
        values = np.zeros(sink.schema.ndim, dtype=np.float64)
        applied = sink.send(self._packet(sink, values, clock.now()))
        assert applied.requested.shape == values.shape
        assert applied.applied.shape == values.shape
        assert not applied.rejected

    def test_hold_does_not_move_state(self, env: tuple[CommandSink, FakeClock]) -> None:
        sink, clock = env
        before = sink.read()
        sink.hold()
        after = sink.read()
        if before is not None and after is not None:
            np.testing.assert_array_equal(before.state, after.state, err_msg="hold 期间状态发生了变化")

    def test_stop_is_idempotent_and_rejects_afterwards(self, env: tuple[CommandSink, FakeClock]) -> None:
        sink, clock = env
        sink.stop()
        sink.stop()
        values = np.zeros(sink.schema.ndim, dtype=np.float64)
        applied = sink.send(self._packet(sink, values, clock.now()))
        assert applied.rejected
        assert applied.dropped == "stopped"

    def test_read_observation_shape(self, env: tuple[CommandSink, FakeClock]) -> None:
        sink, _ = env
        obs = sink.read()
        if obs is None:
            pytest.skip("该 sink 不提供观测")
        assert obs.state.shape == (sink.schema.ndim,)
