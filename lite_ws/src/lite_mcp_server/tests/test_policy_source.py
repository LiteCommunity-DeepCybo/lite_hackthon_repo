"""``PolicyActionSource``：策略侧的动作块与 agent 指令走同一条 30 Hz 契约。"""

from __future__ import annotations

import numpy as np
import pytest

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import SourceConformance

from call_policy_tools.prompt import PromptBook
from call_policy_tools.source import PolicyActionSource
from service_as_policy.schema import joint_schema

pytestmark = pytest.mark.contract


def make_chunk(rows: int = 4, value: float = 0.1) -> np.ndarray:
    return np.full((rows, 16), value)


class Recorder:
    """记录 feed 收到的 prompt，并按需返回/抛错。"""

    def __init__(self, chunk=None, error: Exception | None = None) -> None:
        self.prompts: list[str] = []
        self.chunk = chunk
        self.error = error

    def __call__(self, prompt: str = "") -> np.ndarray | None:
        self.prompts.append(prompt)
        if self.error is not None:
            raise self.error
        return self.chunk


class TestPolicyActionSourceContract(SourceConformance):
    def make_source(self):
        clock = FakeClock(domain="control")
        source = PolicyActionSource(joint_schema(), lambda prompt="": make_chunk(rows=8), clock=clock.now)
        return source, clock


def test_one_row_per_tick_in_order() -> None:
    clock = FakeClock(domain="control")
    chunk = np.arange(16 * 3, dtype=float).reshape(3, 16)
    source = PolicyActionSource(joint_schema(), lambda prompt="": chunk, clock=clock.now)
    seen = []
    for _ in range(3):
        packet = source.poll(None, clock.now())
        assert packet is not None
        seen.append(packet.values.copy())
        clock.advance(1 / 30)
    np.testing.assert_allclose(np.stack(seen), chunk)
    assert source.stats()["samples"] == 3
    assert source.stats()["chunks"] == 1


def test_refills_only_when_queue_is_empty() -> None:
    clock = FakeClock(domain="control")
    feed = Recorder(make_chunk(rows=2))
    source = PolicyActionSource(joint_schema(), feed, clock=clock.now)
    for _ in range(4):
        assert source.poll(None, clock.now()) is not None
    assert len(feed.prompts) == 2  # 两次 refill，而不是每拍都请求


def test_prompt_reaches_the_feed_and_the_packet() -> None:
    clock = FakeClock(domain="control")
    prompts = PromptBook({"pi05": "pick up the red block"})
    feed = Recorder(make_chunk(rows=2))
    source = PolicyActionSource(
        joint_schema(), feed, policy_name="pi05", prompts=prompts, clock=clock.now
    )
    packet = source.poll(None, clock.now())
    assert feed.prompts == ["pick up the red block"]
    assert packet is not None
    assert packet.meta["prompt"] == "pick up the red block"
    assert packet.source.name == "pi05"

    prompts.set("pi05", "place it in the box")
    source.poll(None, clock.now())
    source.poll(None, clock.now())  # 队列排空后重新请求，自然带上新 prompt
    assert feed.prompts[-1] == "place it in the box"


def test_feed_failure_is_contained_and_reported() -> None:
    clock = FakeClock(domain="control")
    source = PolicyActionSource(joint_schema(), Recorder(error=RuntimeError("socket closed")))
    assert source.poll(None, clock.now()) is None
    stats = source.stats()
    assert stats["errors"] == 1
    assert "socket closed" in stats["last_error"]


def test_wrong_chunk_width_is_rejected_not_forwarded() -> None:
    clock = FakeClock(domain="control")
    source = PolicyActionSource(joint_schema(), lambda prompt="": np.zeros((4, 14)))
    assert source.poll(None, clock.now()) is None
    assert "16" in source.stats()["last_error"]


def test_submit_chunk_is_bounded_by_backlog() -> None:
    clock = FakeClock(domain="control")
    source = PolicyActionSource(joint_schema(), lambda prompt="": None, max_backlog_frames=3)
    assert source.submit_chunk(make_chunk(rows=10)) == 3
    assert source.stats()["queue"] == 3


def test_close_stops_producing_and_closes_the_feed() -> None:
    clock = FakeClock(domain="control")

    class Closable(Recorder):
        closed = False

        def close(self) -> None:
            self.closed = True

    feed = Closable(make_chunk())
    source = PolicyActionSource(joint_schema(), feed, clock=clock.now)
    source.poll(None, clock.now())
    source.close()
    assert feed.closed is True
    assert source.poll(None, clock.now()) is None
