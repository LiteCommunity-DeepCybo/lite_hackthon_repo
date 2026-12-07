"""跨进程协议：握手、时间戳本地化、观测往返、超龄拒绝。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.errors import WireError
from dcpolicy.conformance import loopback_schema
from dcpolicy.schema import CameraSpec, Dim, ObservationSchema
from dcpolicy.source import SourceCapabilities
from dcpolicy.types import ActionChunk, Observation, SourceRef
from dcpolicy.wire import (
    PROTOCOL_VERSION,
    ChunkEnvelope,
    Hello,
    adopt_chunk,
    check_handshake,
    decode,
    decode_observation,
    encode,
    encode_observation,
    reject_if_obs_too_old,
)


def make_chunk(now: float = 0.0) -> ActionChunk:
    schema = loopback_schema(dim=3)
    return ActionChunk(
        values=np.arange(6, dtype=np.float64).reshape(2, 3),
        schema=schema,
        dt=0.02,
        t_predict=now,
        source=SourceRef("model", "act-v3", version="ckpt-42"),
        chunk_id=11,
    )


def test_hello_roundtrip() -> None:
    hello = Hello(
        session="s-1",
        schema=loopback_schema(dim=3),
        capabilities=SourceCapabilities(chunked=True, requires_observation=True),
    )
    restored = Hello.from_message(decode(encode(hello.to_message())))
    assert restored.session == "s-1"
    assert restored.schema.fingerprint() == hello.schema.fingerprint()
    assert restored.capabilities.chunked


def test_handshake_accepts_compatible_schema_with_different_period() -> None:
    local = loopback_schema(dim=3, dt=0.02)
    remote = Hello(session="s", schema=loopback_schema(dim=3, dt=0.05), capabilities=SourceCapabilities())
    assert check_handshake(local, remote) is remote


def test_handshake_rejects_protocol_mismatch() -> None:
    hello = Hello(
        session="s",
        schema=loopback_schema(dim=3),
        capabilities=SourceCapabilities(),
        protocol=PROTOCOL_VERSION + 1,
    )
    with pytest.raises(WireError, match="协议版本"):
        check_handshake(loopback_schema(dim=3), hello)


def test_handshake_rejects_schema_mismatch() -> None:
    hello = Hello(session="s", schema=loopback_schema(dim=4), capabilities=SourceCapabilities())
    with pytest.raises(WireError, match="schema 不兼容"):
        check_handshake(loopback_schema(dim=3), hello)


def test_chunk_envelope_roundtrip() -> None:
    envelope = ChunkEnvelope(chunk=make_chunk(now=100.0), sent_at=100.5, producer_latency=0.12)
    restored = ChunkEnvelope.from_message(decode(encode(envelope.to_message())))
    assert restored.chunk.chunk_id == 11
    assert restored.producer_latency == pytest.approx(0.12)
    np.testing.assert_allclose(restored.chunk.values, envelope.chunk.values)


def test_adopt_chunk_restamps_time_into_control_domain() -> None:
    clock = FakeClock(start=5.0, domain="control")
    envelope = ChunkEnvelope(chunk=make_chunk(now=100.0), sent_at=100.5, producer_latency=0.12)
    adopted = adopt_chunk(envelope, clock.now())
    assert adopted.t_predict == 5.0, "远端块必须被重打成控制侧时刻"
    assert adopted.clock_domain == "control"
    assert adopted.meta["producer_sent_at"] == 100.5
    assert adopted.meta["producer"] == "policy-host"


def test_observation_roundtrip_with_images() -> None:
    schema = ObservationSchema(
        state_dims=(Dim("a"), Dim("b")),
        cameras=(CameraSpec("head", 2, 3),),
    )
    obs = Observation(
        state=np.array([1.0, 2.0]),
        schema=schema,
        t_capture=12.5,
        images={"head": np.arange(18, dtype=np.uint8).reshape(2, 3, 3)},
        clock_domain="control",
    )
    restored = decode_observation(decode(encode(encode_observation(obs))))
    np.testing.assert_allclose(restored.state, obs.state)
    np.testing.assert_array_equal(restored.images["head"], obs.images["head"])
    assert restored.schema.compatible(schema)


def test_reject_if_obs_too_old() -> None:
    schema = ObservationSchema(state_dims=(Dim("a"),))
    obs = Observation(state=np.zeros(1), schema=schema, t_capture=1.0)
    reject_if_obs_too_old(obs, 1.2, max_obs_age=0.5)
    with pytest.raises(WireError, match="观测已过期"):
        reject_if_obs_too_old(obs, 2.0, max_obs_age=0.5)


def test_decode_rejects_garbage() -> None:
    with pytest.raises(WireError):
        decode(b"not json")
    with pytest.raises(WireError, match="type"):
        decode(b'{"a": 1}')
