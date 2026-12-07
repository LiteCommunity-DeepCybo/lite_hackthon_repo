"""ModelSource：chunk 队列、滞后作废、远端喂块、post 管线。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.errors import ContractError
from dcpolicy.pipeline import Pipeline
from integrations.normalization import NormStats, UnnormalizeStep
from dcpolicy.conformance import LoopbackConfig, LoopbackPolicy, loopback_schema
from dcpolicy.source import ModelSource
from dcpolicy.types import ActionChunk, SourceRef

from dcpolicy.conformance import make_obs
from dcpolicy.conformance import SourceConformance


def build_source(**kwargs) -> tuple[ModelSource, FakeClock, LoopbackPolicy]:
    clock = FakeClock()
    policy = LoopbackPolicy(LoopbackConfig(chunk_size=8, n_action_steps=4, dim=4, step=0.01))
    source = ModelSource(policy, clock=clock, **kwargs)
    return source, clock, policy


class TestModelSourceConformance(SourceConformance):
    def make_source(self):
        clock = FakeClock()
        policy = LoopbackPolicy(LoopbackConfig(chunk_size=8, n_action_steps=4, dim=4))
        source = ModelSource(policy, clock=clock)
        source.poll(make_obs(source.schema, clock.now()), clock.now())
        return source, clock


def test_one_prediction_serves_execute_steps_packets() -> None:
    source, clock, _ = build_source()
    packets = []
    for _ in range(4):
        obs = make_obs(source.schema, clock.now())
        packets.append(source.poll(obs, clock.now()))
        clock.advance(0.02)
    assert all(p is not None for p in packets)
    assert [p.chunk.index for p in packets] == [0, 1, 2, 3]
    assert source.stats()["predictions"] == 1
    next_packet = source.poll(make_obs(source.schema, clock.now()), clock.now())
    assert next_packet is not None and next_packet.chunk.index == 0
    assert source.stats()["predictions"] == 2


def test_stale_backlog_is_dropped_and_recomputed() -> None:
    source, clock, _ = build_source(max_backlog_frames=5)
    source.poll(make_obs(source.schema, clock.now()), clock.now())
    clock.advance(1.0)
    packet = source.poll(make_obs(source.schema, clock.now()), clock.now())
    assert packet is not None
    assert source.stats()["backlog_drops"] == 1
    assert source.stats()["predictions"] == 2


def test_stale_observation_blocks_prediction() -> None:
    source, clock, _ = build_source(max_obs_age_frames=2)
    stale = make_obs(source.schema, clock.now() - 1.0)
    assert source.poll(stale, clock.now()) is None
    assert source.stats()["stale_obs_drops"] == 1


def test_missing_observation_blocks_prediction() -> None:
    source, clock, _ = build_source()
    assert source.poll(None, clock.now()) is None
    assert source.stats()["predictions"] == 0


def test_post_pipeline_applies_at_prediction_time() -> None:
    clock = FakeClock()
    policy = LoopbackPolicy(LoopbackConfig(chunk_size=4, n_action_steps=2, dim=3, step=0.5))
    stats = NormStats(mean=(0.0, 0.0, 0.0), std=(2.0, 2.0, 2.0))
    post = Pipeline([UnnormalizeStep(stats)])
    source = ModelSource(policy, clock=clock, post=post, schema=post.adapt(policy.action_schema))
    packet = source.poll(make_obs(source.schema, clock.now()), clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values, [0.0, 0.0, 0.0])
    clock.advance(0.02)
    second = source.poll(make_obs(source.schema, clock.now()), clock.now())
    assert second is not None
    np.testing.assert_allclose(second.values, [1.0, 1.0, 1.0])  # 0.5 * 2.0


def test_remote_mode_accepts_submitted_chunks() -> None:
    clock = FakeClock()
    schema = loopback_schema(dim=4)
    source = ModelSource(None, clock=clock, schema=schema)
    assert source.poll(make_obs(schema, clock.now()), clock.now()) is None
    chunk = ActionChunk(
        values=np.full((4, 4), 0.25),
        schema=schema,
        dt=0.02,
        t_predict=clock.now(),
        source=SourceRef("model", "remote"),
        chunk_id=7,
    )
    source.submit_chunk(chunk)
    packet = source.poll(None, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values, 0.25)
    assert source.stats()["chunk_id"] == 7


def test_remote_mode_rejects_incompatible_schema() -> None:
    clock = FakeClock()
    source = ModelSource(None, clock=clock, schema=loopback_schema(dim=4))
    bad = ActionChunk(
        values=np.zeros((2, 5)),
        schema=loopback_schema(dim=5),
        dt=0.02,
        t_predict=clock.now(),
        source=SourceRef("model", "remote"),
    )
    with pytest.raises(ContractError):
        source.submit_chunk(bad)


def test_reset_clears_queue_and_policy_state() -> None:
    source, clock, policy = build_source()
    source.poll(make_obs(source.schema, clock.now()), clock.now())
    source.reset()
    assert source.stats()["queued"] == 0
    assert policy._phase == 0


def test_constructor_rejects_incompatible_schema_without_pipeline() -> None:
    clock = FakeClock()
    policy = LoopbackPolicy(LoopbackConfig(dim=4))
    with pytest.raises(ContractError):
        ModelSource(policy, clock=clock, schema=loopback_schema(dim=5))
