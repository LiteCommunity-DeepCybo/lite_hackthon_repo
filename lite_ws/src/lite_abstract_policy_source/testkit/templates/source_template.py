"""ActionSource 契约测试模板（模型源 / 遥操源都用同一套）。

模型与遥操的差异只在"怎么产出"，契约完全一样：一拍至多一个 ``ActionPacket``，
时间戳不来自未来，``t_target`` 由调度侧盖章，复位幂等。
"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.conformance import SourceConformance, make_obs
from dcpolicy.policy import ResetScope
from dcpolicy.schema import ActionSchema, Dim
from dcpolicy.source import ActionSource, SourceCapabilities
from dcpolicy.types import ActionPacket, AppliedAction, Observation, SourceRef

pytestmark = pytest.mark.contract

SCHEMA = ActionSchema(dims=tuple(Dim(f"j{i}") for i in range(4)), control_period=1 / 30)


class DummySource(ActionSource):
    """最小可用源；把 ``poll`` 换成你的实现。"""

    name = "dummy-source"

    def __init__(self) -> None:
        self._queue: list[np.ndarray] = []
        self.primes = 0
        self.feedback: list = []
        self._value = 0.0

    @property
    def schema(self) -> ActionSchema:
        return SCHEMA

    @property
    def capabilities(self) -> SourceCapabilities:
        return SourceCapabilities(chunked=False, requires_observation=False)

    def reset(self, scope: ResetScope = ResetScope.EPISODE) -> None:
        self._queue.clear()
        self._value = 0.0

    def prime(self, obs: Observation | None) -> None:
        self.primes += 1

    def poll(self, obs: Observation | None, now: float) -> ActionPacket | None:
        # TODO: 换成真实产出（模型推理 / 设备读数）
        if self._queue:
            values = self._queue.pop(0)
        else:
            self._value += 0.01
            values = np.full(SCHEMA.ndim, self._value)
        return ActionPacket(
            values=values,
            schema=SCHEMA,
            t_predict=now,
            source=SourceRef("scripted", self.name),
        )

    def on_feedback(self, feedback) -> None:
        self.feedback.append(feedback)


class TestDummySourceContract(SourceConformance):
    def make_source(self):
        from dcpolicy.clock import FakeClock

        return DummySource(), FakeClock()


# ── 实现特有 ────────────────────────────────────────────────────────────────


def test_poll_returns_one_packet_per_call() -> None:
    source = DummySource()
    packet = source.poll(None, 1.0)
    assert packet is not None and packet.values.shape == (SCHEMA.ndim,)


def test_chunked_source_serves_queue_before_recomputing() -> None:
    # TODO: 若你的源是块式，断言"一块用完之前不重复请求"
    source = DummySource()
    source._queue = [np.zeros(SCHEMA.ndim), np.ones(SCHEMA.ndim)]
    first = source.poll(None, 0.0)
    second = source.poll(None, 0.0)
    assert first is not None and second is not None
    np.testing.assert_allclose(first.values, 0.0)
    np.testing.assert_allclose(second.values, 1.0)


def test_prime_is_idempotent_and_safe_without_observation() -> None:
    source = DummySource()
    source.prime(None)
    source.prime(None)
    assert source.primes == 2
    assert source.poll(None, 0.0) is not None


def test_feedback_is_forwarded_to_source() -> None:
    from dcpolicy.types import SinkFeedback

    source = DummySource()
    source.on_feedback(SinkFeedback(t_received=0.0, state="RUNNING"))
    assert len(source.feedback) == 1


@pytest.mark.hardware
@pytest.mark.skip(reason="硬件用例：设备断连/超时重连（模板占位）")
def test_device_disconnect_returns_none() -> None:
    raise AssertionError("unreachable")
