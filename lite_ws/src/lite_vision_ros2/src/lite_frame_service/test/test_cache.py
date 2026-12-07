"""最新帧缓存/新鲜度判定的纯逻辑测试（无 ROS、无硬件）。"""

from __future__ import annotations

import threading
import time

import pytest

from lite_frame_service.cache import LatestFrame, Frame


class FakeStamp:
    def __init__(self, sec: int, nanosec: int) -> None:
        self.sec = sec
        self.nanosec = nanosec


class FakeHeader:
    def __init__(self, frame_id: str = "head", stamp: FakeStamp | None = None) -> None:
        self.frame_id = frame_id
        self.stamp = stamp if stamp is not None else FakeStamp(0, 0)


class FakeImage:
    def __init__(self, data: bytes = b"\xff\xd8jpeg\xff\xd9", frame_id: str = "head",
                 stamp: FakeStamp | None = None, fmt: str = "jpeg") -> None:
        self.data = data
        self.format = fmt
        self.header = FakeHeader(frame_id, stamp)


def make_cache(name: str = "head", topic: str = "/head/image_raw/compressed") -> LatestFrame:
    return LatestFrame(name, topic)


def test_empty_cache_reports_no_frame() -> None:
    cache = make_cache()
    assert cache.latest() is None
    frame, reason = cache.wait_fresh(timeout_s=0.05, fresh_age_s=0.5)
    assert frame is None
    assert "no frame received yet" in reason


def test_fresh_frame_is_returned_immediately() -> None:
    cache = make_cache()
    cache.on_message(FakeImage())
    started = time.monotonic()
    frame, reason = cache.wait_fresh(timeout_s=1.0, fresh_age_s=0.5)
    assert frame is not None and reason == ""
    assert frame.camera == "head"
    assert frame.data == b"\xff\xd8jpeg\xff\xd9"
    assert frame.frame_id == "head"
    assert time.monotonic() - started < 0.2       # 不该真的等满 timeout


def test_wait_returns_next_frame_when_cache_is_stale() -> None:
    cache = make_cache()
    cache.on_message(FakeImage(b"old"))
    time.sleep(0.05)
    result: dict[str, object] = {}

    def consumer() -> None:
        result["value"] = cache.wait_fresh(timeout_s=2.0, fresh_age_s=0.01)

    thread = threading.Thread(target=consumer)
    thread.start()
    time.sleep(0.15)
    assert "value" not in result                 # 还在等新帧
    cache.on_message(FakeImage(b"new"))
    thread.join(timeout=2.0)
    frame, reason = result["value"]              # type: ignore[misc]
    assert frame is not None and reason == ""
    assert frame.data == b"new"


def test_stale_cache_times_out_instead_of_returning_old_image() -> None:
    cache = make_cache()
    cache.on_message(FakeImage())
    time.sleep(0.05)
    frame, reason = cache.wait_fresh(timeout_s=0.05, fresh_age_s=0.01)
    assert frame is None                         # 宁可不给，也不给旧图
    assert "ms old" in reason and "stalled" in reason


def test_empty_message_is_ignored() -> None:
    cache = make_cache()
    cache.on_message(FakeImage(b""))
    assert cache.latest() is None
    assert cache.frames == 0


def test_frame_rate_is_estimated() -> None:
    cache = make_cache()
    for _ in range(40):
        cache.on_message(FakeImage())
        time.sleep(0.02)
    status = cache.status(stale_after_s=5.0)
    assert status["available"] is True
    assert status["frames"] == 40
    assert status["fps"] is not None and 25.0 < status["fps"] < 80.0


def test_status_unavailable_when_no_frame() -> None:
    status = make_cache().status(stale_after_s=2.0)
    assert status["available"] is False
    assert status["age_s"] is None
    assert status["fps"] is None


def test_status_marks_stale_stream() -> None:
    cache = make_cache()
    cache.on_message(FakeImage())
    time.sleep(0.05)
    assert cache.status(stale_after_s=0.01)["available"] is False
    assert cache.status(stale_after_s=5.0)["available"] is True


def test_set_size_backfills_dimensions_without_touching_freshness() -> None:
    cache = make_cache()
    cache.on_message(FakeImage())
    before = cache.latest()
    cache.set_size(1280, 720)
    after = cache.latest()
    assert (after.width, after.height) == (1280, 720)
    assert after.seq == before.seq and after.data == before.data
    assert cache.status(stale_after_s=5.0)["width"] == 1280


def test_header_stamp_is_parsed_and_missing_stamp_is_none() -> None:
    cache = make_cache()
    cache.on_message(FakeImage(stamp=FakeStamp(1000, 500_000_000)))
    frame = cache.latest()
    assert frame.stamp_s == pytest.approx(1000.5)

    class NoHeader:
        data = b"\xff\xd8x\xff\xd9"
        format = "jpeg"

    cache2 = make_cache()
    cache2.on_message(NoHeader())
    assert cache2.latest() is not None
    assert cache2.latest().stamp_s is None


def test_age_is_monotonic_and_never_negative() -> None:
    frame = Frame(camera="head", data=b"x", stamp_s=None, received_at=time.monotonic(), seq=1)
    assert frame.age() >= 0.0
    assert frame.age(now=frame.received_at - 1.0) == 0.0
