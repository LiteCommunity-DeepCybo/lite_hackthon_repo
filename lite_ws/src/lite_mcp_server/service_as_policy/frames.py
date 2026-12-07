"""单帧视觉客户端：把 ``lite_vision`` 的**请求-服务**快照包装成 MCP 的取图来源。

设计（与 ``lite_vision_ros2#7`` 对齐）：

* **MCP 不推流、不碰设备**：每次工具调用发一次 ``CaptureFrame`` 请求；
* 服务端是**纯消费者**：它订阅 ``usb_cam`` / RealSense 已经发布的 ``.../image_raw/compressed``
  并只缓存**最新一帧**（不排队、不积压）。所以拿到的可能是"刚刚那一帧"（几十 ms 内），
  也可能是"至少 N 秒前的那一帧"——**以 ``age_s`` 为准**，别假设是零延迟的实时画面；
* 服务端有新鲜度上限（默认 ``fresh_age_s=0.5 s``）：缓存帧比这个旧就等一帧更新的，
  最多等 ``timeout_s``；**等不到返回 ``ok=false``**，绝不拿旧图充数。因此这里的失败是
  "现在看不到"，不是"给你一张过期的"；
* 传输与纯逻辑分离（沿用 ``depth.py`` / ``depth_ros.py`` 的拆法）：
  本文件不 import rclpy，可以用假 transport 完整单测。

工具契约不变：``get_camera_image(camera, max_width, quality, wait_s, rotate_deg, save_path)``。
其中 ``wait_s`` 语义是"最多等多久拿到一帧够新的"（映射到 srv 的 ``timeout_s``）。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Mapping, Protocol

DEFAULT_CAMERA_NAMES: tuple[str, ...] = ("head", "wrist_left", "wrist_right")

# agent 更习惯说 left/right；两个名字都收。
CAMERA_ALIASES: Mapping[str, str] = {
    "head": "head",
    "wrist_left": "wrist_left",
    "left": "wrist_left",
    "wrist_right": "wrist_right",
    "right": "wrist_right",
}

#: 超过这个"年龄"就不报数（大概率是时钟域不同，例如仿真时间戳）
MAX_TRUSTED_AGE_S = 300.0

DEFAULT_FRAME_SERVICE = "/lite_vision/frame/capture"
DEFAULT_DESCRIBE_SERVICE = "/lite_vision/cameras"


class FrameError(RuntimeError):
    """一次抓帧失败（节点回了 ok=false，或服务不可达/超时）。"""


@dataclass(frozen=True)
class FrameConfig:
    frame_service: str = DEFAULT_FRAME_SERVICE
    describe_service: str = DEFAULT_DESCRIBE_SERVICE
    timeout_s: float = 2.0
    save_dir: str | None = None


@dataclass(frozen=True)
class CapturedFrame:
    camera: str
    data: bytes
    encoding: str = "jpeg"
    width: int = 0
    height: int = 0
    frame_id: str = ""
    stamp_s: float | None = None
    saved_path: str | None = None

    def age(self, now: float | None = None) -> float | None:
        """这一帧离"现在"有多旧（拿不到时间戳就返回 None，不编造）。

        ⚠️ ROS 的 ``header.stamp`` 是 **epoch 秒**（墙上时间），必须用 ``time.time()`` 对齐；
        早先用 ``time.monotonic()`` 相减会得到负数并被 clamp 成 0.0（表现为"永远是 0"）。
        若时间戳来自仿真/单调时钟（明显小于 epoch），`age` 会返回 None 而不是编造一个数。
        """
        if self.stamp_s is None:
            return None
        reference = time.time() if now is None else now
        age = reference - float(self.stamp_s)
        if age < 0 or age > MAX_TRUSTED_AGE_S:
            # 时钟域不可比（monotonic / 仿真时间）或这一帧老到没有参考价值：不猜，如实说不确定
            return None
        return age


class FrameTransport(Protocol):
    """ROS 侧要实现的两个调用；单测里用假实现。"""

    def capture(
        self, camera: str, *, timeout_s: float, save_file: bool = False, save_path: str = ""
    ) -> Mapping[str, Any]: ...

    def describe(self) -> Mapping[str, Any]: ...


@dataclass
class FrameClient:
    """工具层用的门面：名字解析 + 错误归一 + describe 缓存。"""

    transport: FrameTransport
    names: tuple[str, ...] = DEFAULT_CAMERA_NAMES
    default_timeout_s: float = 2.0
    save_dir: str | None = None
    describe_ttl_s: float = 2.0
    clock: Any = time.monotonic
    _describe_cache: dict[str, Any] | None = field(default=None, repr=False)
    _describe_at: float | None = field(default=None, repr=False)

    # --- 名字 -----------------------------------------------------------
    def camera_names(self) -> tuple[str, ...]:
        return tuple(self.names)

    def resolve(self, name: str) -> str:
        key = str(name or "").strip().lower()
        if key in ("all", "*", "every"):
            return "all"
        canonical = CAMERA_ALIASES.get(key)
        if canonical is None or canonical not in self.names:
            raise KeyError(
                f"unknown camera {name!r}; available: {sorted(self.names)} "
                "(aliases: left -> wrist_left, right -> wrist_right, all)"
            )
        return canonical

    # --- 抓帧 -----------------------------------------------------------
    def capture(
        self,
        camera: str,
        *,
        timeout_s: float | None = None,
        save_file: bool = False,
        save_path: str = "",
    ) -> CapturedFrame:
        canonical = self.resolve(camera)
        timeout = self.default_timeout_s if timeout_s is None else max(0.0, float(timeout_s))
        reply = self.transport.capture(
            canonical, timeout_s=timeout, save_file=save_file, save_path=save_path
        )
        return self._frame_from(canonical, reply)

    def _frame_from(self, camera: str, reply: Mapping[str, Any]) -> CapturedFrame:
        if not reply.get("ok"):
            raise FrameError(str(reply.get("message") or "capture failed"))
        data = reply.get("image") or reply.get("data") or b""
        if not data:
            raise FrameError(f"{camera}: capture returned an empty image")
        encoding = str(reply.get("encoding") or "jpeg").lower()
        if encoding not in ("jpeg", "jpg"):
            raise FrameError(f"{camera}: unsupported encoding {encoding!r} (expected jpeg)")
        return CapturedFrame(
            camera=str(reply.get("camera") or camera),
            data=bytes(data),
            encoding="jpeg",
            width=int(reply.get("width") or 0),
            height=int(reply.get("height") or 0),
            frame_id=str(reply.get("frame_id") or ""),
            stamp_s=reply.get("stamp_s"),
            saved_path=str(reply.get("saved_path") or "") or None,
        )

    # --- 相机清单（给 capabilities 用）-----------------------------------
    def describe(self, *, refresh: bool = False) -> dict[str, Any]:
        now = self.clock()
        fresh = (
            self._describe_cache is not None
            and self._describe_at is not None
            and (now - self._describe_at) < self.describe_ttl_s
        )
        if fresh and not refresh:
            return dict(self._describe_cache or {})
        try:
            reply = self.transport.describe()
        except Exception as exc:  # 服务没起/类型缺失：如实说不可用，不谎报
            payload = {"available": False, "detail": f"{type(exc).__name__}: {exc}", "cameras": {}}
            self._describe_cache = payload
            self._describe_at = now
            return dict(payload)
        payload = self._describe_from(reply)
        self._describe_cache = payload
        self._describe_at = now
        return dict(payload)

    def _describe_from(self, reply: Mapping[str, Any]) -> dict[str, Any]:
        if not reply.get("ok"):
            return {
                "available": False,
                "detail": str(reply.get("message") or "describe failed"),
                "cameras": {},
            }
        cameras = reply.get("cameras") or {}
        if not isinstance(cameras, dict):
            cameras = {}
        return {"available": bool(cameras), "detail": str(reply.get("message") or ""), "cameras": cameras}


def build_client(config: FrameConfig, transport: FrameTransport, **kwargs: Any) -> FrameClient:
    """按配置组装门面（节点里一行调用，测试里也可复用）。"""
    return FrameClient(
        transport,
        default_timeout_s=config.timeout_s,
        save_dir=config.save_dir,
        **kwargs,
    )
