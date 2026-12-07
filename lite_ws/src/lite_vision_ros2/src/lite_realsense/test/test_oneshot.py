"""一次性取帧状态机：超时、首帧、幂等。"""

from __future__ import annotations

import threading
import time

import pytest

from lite_realsense.oneshot import OneShot


def test_returns_first_message_only() -> None:
    shot = OneShot(timeout_s=1.0)
    shot.on_message("first")
    shot.on_message("second")
    msg, waited = shot.wait()
    assert msg == "first" and waited >= 0.0


def test_times_out_without_message() -> None:
    shot = OneShot(timeout_s=0.05)
    msg, waited = shot.wait()
    assert msg is None
    assert waited >= 0.05


def test_message_arriving_from_another_thread_wakes_the_waiter() -> None:
    shot = OneShot(timeout_s=2.0)

    def produce() -> None:
        time.sleep(0.05)
        shot.on_message("late")

    threading.Thread(target=produce, daemon=True).start()
    msg, waited = shot.wait()
    assert msg == "late"
    assert waited < 1.0


def test_negative_timeout_is_rejected() -> None:
    with pytest.raises(ValueError):
        OneShot(timeout_s=-1.0)
