"""最新帧缓存（无 ROS 依赖，便于单测）。

服务的语义就三件事：

1. 订阅回调**只更新一帧**（不排队、不积压）——Agent 要的是"现在看到什么"；
2. 缓存帧"够新"（``age <= fresh_age_s``）就直接返回，不必等下一帧；
3. 不够新就等一帧更新的，最多 ``timeout_s``；仍然没有就**如实失败**，不返回旧图。
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any

# 帧率估算窗口：0.5 s 对 10 Hz / 30 Hz 都是 5 / 15 帧，够稳且半秒内就有读数
RATE_WINDOW_S = 0.5


@dataclass(frozen=True)
class Frame:
    camera: str
    data: bytes
    stamp_s: float | None          # 消息头时间戳（epoch 秒）；取不到为 None
    received_at: float             # 本机收到时刻（monotonic），用于"新鲜度"
    seq: int
    fmt: str = "jpeg"
    frame_id: str = ""
    width: int = 0
    height: int = 0

    def age(self, now: float | None = None) -> float:
        return max(0.0, (time.monotonic() if now is None else now) - self.received_at)


class LatestFrame:
    """单相机的最新帧槽位（线程安全）。"""

    def __init__(self, name: str, topic: str) -> None:
        self.name = name
        self.topic = topic
        self._cond = threading.Condition()
        self._frame: Frame | None = None
        self._seq = 0
        self.frames = 0
        self._first_received_at: float | None = None
        self._last_rate_at: float | None = None
        self._rate_count = 0
        self.fps: float | None = None

    # --- 生产侧 ---------------------------------------------------------
    def on_message(self, msg: Any) -> None:
        """``sensor_msgs/CompressedImage`` 回调；异常不能影响订阅。"""
        data = getattr(msg, "data", None)
        if not data:
            return
        now = time.monotonic()
        with self._cond:
            self._seq += 1
            self._frame = Frame(
                camera=self.name,
                data=bytes(data),
                stamp_s=_stamp(msg),
                received_at=now,
                seq=self._seq,
                fmt=str(getattr(msg, "format", "") or "jpeg"),
                frame_id=str(getattr(getattr(msg, "header", None), "frame_id", "") or ""),
            )
            self.frames += 1
            if self._first_received_at is None:
                self._first_received_at = now
            # 帧率用固定窗口粗算（DescribeCameras 里给现场看，不追求精确）
            if self._last_rate_at is None:
                self._last_rate_at = now
                self._rate_count = 0
            self._rate_count += 1
            elapsed = now - self._last_rate_at
            if elapsed >= RATE_WINDOW_S:
                self.fps = self._rate_count / elapsed
                self._last_rate_at = now
                self._rate_count = 0
            self._cond.notify_all()

    def set_size(self, width: int, height: int) -> None:
        """回填分辨率（首帧解析一次）；不改动新鲜度。"""
        with self._cond:
            frame = self._frame
            if frame is None or (frame.width, frame.height) == (width, height):
                return
            self._frame = Frame(
                camera=frame.camera, data=frame.data, stamp_s=frame.stamp_s,
                received_at=frame.received_at, seq=frame.seq, fmt=frame.fmt,
                width=int(width), height=int(height), frame_id=frame.frame_id,
            )

    # --- 消费侧 ---------------------------------------------------------
    def latest(self) -> Frame | None:
        with self._cond:
            return self._frame

    def wait_fresh(self, *, timeout_s: float, fresh_age_s: float) -> tuple[Frame | None, str]:
        """返回 ``(frame, reason)``；``frame is None`` 时 reason 说明为什么。"""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._cond:
            while True:
                now = time.monotonic()
                frame = self._frame
                if frame is not None and frame.age(now) <= fresh_age_s:
                    return frame, ""
                remaining = deadline - now
                if remaining <= 0:
                    if frame is None:
                        return None, f"no frame received yet on {self.topic}"
                    return None, (
                        f"newest frame is {frame.age(now) * 1000:.0f} ms old "
                        f"(>{fresh_age_s * 1000:.0f} ms) on {self.topic}; stream stalled?"
                    )
                self._cond.wait(remaining)

    def status(self, *, stale_after_s: float) -> dict[str, Any]:
        with self._cond:
            frame = self._frame
            fps = self.fps
            frames = self.frames
            first = self._first_received_at
        if frame is None:
            return {"topic": self.topic, "available": False, "age_s": None, "fps": None, "frames": frames}
        age = frame.age()
        return {
            "topic": self.topic,
            "available": age <= stale_after_s,
            "age_s": round(age, 3),
            "fps": None if fps is None else round(fps, 1),
            "frames": frames,
            "width": frame.width,
            "height": frame.height,
            "stamp_s": frame.stamp_s,
            "uptime_s": None if first is None else round(time.monotonic() - first, 1),
        }


def _stamp(msg: Any) -> float | None:
    """``msg.header.stamp`` → epoch 秒（取不到就 None，不编造）。"""
    try:
        stamp = msg.header.stamp
        nsec = getattr(stamp, "nanosec", None)
        if nsec is None:
            nsec = getattr(stamp, "nsecs", 0)
        return float(stamp.sec) + float(nsec) * 1e-9
    except Exception:
        return None
