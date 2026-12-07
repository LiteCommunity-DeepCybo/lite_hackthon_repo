"""CommandSink 基类行为：拒绝语义、hold、观测形状（不做夹取）。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink, SinkConformance, observation_schema_for
from dcpolicy.schema import ActionSchema, Dim
from dcpolicy.types import ActionPacket, SourceRef
from integrations.ros2_sink import Ros2CommandSink


def schema() -> ActionSchema:
    return ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)))


def packet_for(sink, values) -> ActionPacket:
    return ActionPacket(
        values=np.asarray(values, dtype=np.float64),
        schema=sink.schema,
        t_predict=0.0,
        source=SourceRef("scripted", "test"),
    )


class TestFakeSinkConformance(SinkConformance):
    def make_sink(self):
        clock = FakeClock()
        return FakeSink(schema(), clock=clock), clock


class TestRos2SinkConformance(SinkConformance):
    def make_sink(self):
        clock = FakeClock()
        sch = schema()
        sink = Ros2CommandSink(
            sch,
            clock=clock,
            obs_schema=observation_schema_for(sch),
            publish=lambda values: None,
            read_state=lambda: np.zeros(sch.ndim),
        )
        return sink, clock


def test_perfect_tracking_moves_state_to_requested() -> None:
    clock = FakeClock()
    sink = FakeSink(schema(), clock=clock)
    applied = sink.send(packet_for(sink, [0.5, -0.5, 2.0, 0.0]))
    np.testing.assert_allclose(applied.applied, [0.5, -0.5, 2.0, 0.0])
    np.testing.assert_allclose(sink.state, [0.5, -0.5, 2.0, 0.0])


def test_injected_failure_is_reported_not_raised() -> None:
    clock = FakeClock()
    sink = FakeSink(schema(), clock=clock, fail_after=0)
    assert sink.send(packet_for(sink, [0.0] * 4)).dropped == "injected_failure"


def test_ros2_sink_publishes_named_values_in_schema_order() -> None:
    clock = FakeClock()
    sch = schema()
    published: list[dict[str, float]] = []
    stops: list[bool] = []
    holds: list[bool] = []
    sink = Ros2CommandSink(
        sch,
        clock=clock,
        obs_schema=observation_schema_for(sch),
        publish=lambda values: published.append(dict(values)),
        read_state=lambda: np.zeros(sch.ndim),
        hold_fn=lambda: holds.append(True),
        stop_fn=lambda: stops.append(True),
    )
    sink.send(packet_for(sink, [0.1, 0.2, 0.3, 0.4]))
    assert list(published[0]) == list(sch.names)
    sink.hold()
    sink.stop()
    assert holds == [True] and stops == [True]


def test_ros2_sink_rejects_when_not_ready() -> None:
    clock = FakeClock()
    sch = schema()
    ready = {"value": False}
    sink = Ros2CommandSink(
        sch,
        clock=clock,
        obs_schema=observation_schema_for(sch),
        publish=lambda values: None,
        read_state=lambda: np.zeros(sch.ndim),
        ready=lambda: ready["value"],
    )
    assert sink.send(packet_for(sink, [0.0] * 4)).dropped == "not_ready"
    ready["value"] = True
    assert not sink.send(packet_for(sink, [0.0] * 4)).rejected


def test_ros2_sink_detects_state_dim_mismatch() -> None:
    clock = FakeClock()
    sch = schema()
    sink = Ros2CommandSink(
        sch,
        clock=clock,
        obs_schema=observation_schema_for(sch),
        publish=lambda values: None,
        read_state=lambda: np.zeros(2),
    )
    with pytest.raises(ValueError, match="维度"):
        sink.read()
