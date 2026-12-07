"""单帧视觉链路：客户端纯逻辑 + 工具返回形态（无 ROS）。

真实服务在视觉仓库（``lite_vision_ros2#7``）；这里用假 transport 固化 MCP 侧契约：
**按需一次请求**、失败如实上报、工具签名/返回不变。服务端只缓存最新一帧（有新鲜度上限），
所以 ``age_s`` 必须由客户端如实透传，不能用"刚请求的，所以很新"来糊弄。
"""

from __future__ import annotations

import io
import json

import pytest

from service_as_policy.camera_tools import camera_status, frames_available, get_camera_image
from service_as_policy.frames import (
    CAMERA_ALIASES,
    CapturedFrame,
    FrameClient,
    FrameConfig,
    FrameError,
)
from service_as_policy.images import process_jpeg

pytest.importorskip("PIL", reason="Pillow not installed (pip install 'pillow>=10')")


def make_jpeg(width: int = 1280, height: int = 720, color=(120, 60, 30)) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", (width, height), color).save(buf, format="JPEG", quality=90)
    return buf.getvalue()


class FakeTransport:
    """可编程的服务端：记录请求，按相机返回/抛错。"""

    def __init__(self, *, ok: bool = True, jpeg: bytes | None = None, error: str = "") -> None:
        self.ok = ok
        self.jpeg = jpeg if jpeg is not None else make_jpeg()
        self.error = error
        self.calls: list[dict] = []
        self.describe_calls = 0
        self.describe_reply: dict = {
            "ok": True,
            "message": "",
            "cameras": {
                "head": {
                    "name": "head",
                    "topic": "/deepcybo/lite/camera/head/image_raw/compressed",
                    "available": True,
                    "publishers": 1,
                    "fps": 9.9,
                    "age_s": 0.04,
                    "width": 1280,
                    "height": 720,
                    "frames": 812,
                    "uptime_s": 82.0,
                    "detail": "",
                },
                "wrist_left": {
                    "name": "wrist_left",
                    "topic": "/deepcybo/lite/camera/wrist_left/image_raw/compressed",
                    "available": False,
                    "publishers": 0,
                    "fps": None,
                    "age_s": None,
                    "width": 0,
                    "height": 0,
                    "frames": 0,
                    "uptime_s": None,
                    "detail": "no publisher on topic",
                },
            },
        }
        self.describe_error: Exception | None = None

    def capture(self, camera, *, timeout_s, save_file=False, save_path=""):
        self.calls.append(
            {"camera": camera, "timeout_s": timeout_s, "save_file": save_file, "save_path": save_path}
        )
        if not self.ok:
            return {"ok": False, "message": self.error or "camera not available"}
        return {
            "ok": True,
            "message": "ok",
            "camera": camera,
            "width": 1280,
            "height": 720,
            "encoding": "jpeg",
            "frame_id": "camera_color_optical_frame",
            "stamp_s": None,
            "image": self.jpeg,
            "saved_path": "",
        }

    def describe(self):
        self.describe_calls += 1
        if self.describe_error is not None:
            raise self.describe_error
        return self.describe_reply


def make_client(**kwargs) -> tuple[FrameClient, FakeTransport]:
    transport = FakeTransport(**{k: v for k, v in kwargs.items() if k in ("ok", "jpeg", "error")})
    return FrameClient(transport, default_timeout_s=2.0), transport


def payload_of(blocks) -> dict:
    return json.loads(blocks[0])


# --- 客户端纯逻辑 -----------------------------------------------------------
def test_one_service_call_per_camera() -> None:
    client, transport = make_client()
    frame = client.capture("head")
    assert isinstance(frame, CapturedFrame)
    assert transport.calls == [
        {"camera": "head", "timeout_s": 2.0, "save_file": False, "save_path": ""}
    ]
    assert frame.width == 1280 and frame.height == 720
    assert frame.encoding == "jpeg"


def test_wait_s_maps_to_service_timeout() -> None:
    client, transport = make_client()
    client.capture("left", timeout_s=0.4)          # 别名 left → wrist_left
    assert transport.calls[0]["camera"] == "wrist_left"
    assert transport.calls[0]["timeout_s"] == pytest.approx(0.4)


def test_service_failure_becomes_frame_error() -> None:
    client, _ = make_client(ok=False, error="wrist_left: device busy (EBUSY)")
    with pytest.raises(FrameError) as exc:
        client.capture("wrist_left")
    assert "EBUSY" in str(exc.value)


def test_unknown_camera_lists_alternatives() -> None:
    client, _ = make_client()
    with pytest.raises(KeyError) as exc:
        client.resolve("front")
    assert "available" in str(exc.value)
    assert CAMERA_ALIASES["right"] == "wrist_right"


def test_describe_is_cached_for_a_short_ttl() -> None:
    now = {"t": 100.0}
    client, transport = make_client()
    client.clock = lambda: now["t"]
    first = client.describe()
    client.describe()
    assert transport.describe_calls == 1          # 第二次数的是缓存
    assert first["cameras"]["head"]["available"] is True
    now["t"] += 5.0
    client.describe()
    assert transport.describe_calls == 2          # 过期后重新问


def test_describe_failure_is_reported_not_raised() -> None:
    client, transport = make_client()
    transport.describe_error = RuntimeError("service not available")
    info = client.describe()
    assert info["available"] is False
    assert "service not available" in info["detail"]


# --- 工具返回形态（对外契约不变）-------------------------------------------
def test_tool_returns_text_then_images_and_keeps_old_fields() -> None:
    client, _ = make_client()
    blocks = get_camera_image(client, camera="head", wait_s=1.0)
    payload = payload_of(blocks)
    assert payload["ok"] is True and payload["count"] == 1
    assert len(blocks) == 2                        # 文本 + 一张图
    entry = payload["images"][0]
    for key in ("camera", "age_s", "latency_ms", "width", "height", "source_width",
                "source_height", "bytes", "mime", "rotate_deg", "quality"):
        assert key in entry, key
    assert (entry["width"], entry["height"]) == (1280, 720)  # 默认就是 720p，不缩
    assert entry["age_s"] is None                  # 服务没给时间戳 → 不编造


def test_max_width_still_downscales_when_asked() -> None:
    """默认 720p；调用方显式给更小的 max_width 时才缩（省 token 的路径）。"""
    client, _ = make_client()
    entry = payload_of(get_camera_image(client, camera="head", max_width=640))["images"][0]
    assert (entry["width"], entry["height"]) == (640, 360)


def test_all_requests_three_cameras_in_order() -> None:
    client, transport = make_client()
    payload = payload_of(get_camera_image(client, camera="all", max_width=320))
    assert [c["camera"] for c in transport.calls] == ["head", "wrist_left", "wrist_right"]
    assert payload["ok"] is True and payload["count"] == 3


def test_partial_failure_lists_errors_but_keeps_good_frames() -> None:
    class Flaky(FakeTransport):
        def capture(self, camera, **kwargs):
            if camera == "wrist_right":
                return {"ok": False, "message": "device busy"}
            return super().capture(camera, **kwargs)

    transport = Flaky()
    client = FrameClient(transport, default_timeout_s=1.0)
    payload = payload_of(get_camera_image(client, camera="all", wait_s=1.0))
    assert payload["ok"] is True and payload["count"] == 2
    assert [e["camera"] for e in payload["errors"]] == ["wrist_right"]


def test_all_failing_is_a_clean_error() -> None:
    client, _ = make_client(ok=False, error="service not available")
    payload = payload_of(get_camera_image(client, camera="all"))
    assert payload["ok"] is False
    assert "No camera frame available" in payload["reason"]
    assert "waited_s" in payload, "失败时也要回答'卡了多久'（评审第 1 条）"
    assert payload["waited_s"] < 5.0


def test_unwired_node_refuses_clearly() -> None:
    payload = payload_of(get_camera_image(None))
    assert payload["ok"] is False
    assert "not registered" in payload["reason"]
    assert "waited_s" in payload


def test_bad_argument_failures_also_report_elapsed() -> None:
    client, _ = make_client()
    for kwargs in ({"camera": "front"}, {"quality": "high"}, {"wait_s": "soon"}):
        payload = payload_of(get_camera_image(client, **kwargs))
        assert payload["ok"] is False, kwargs
        assert "waited_s" in payload, kwargs


def test_bad_jpeg_is_reported_per_camera() -> None:
    client, _ = make_client(jpeg=b"not a jpeg")
    payload = payload_of(get_camera_image(client, camera="head"))
    assert payload["ok"] is False
    assert "cannot process frame" in payload["reason"]
    assert payload["waited_s"] < 5.0


def test_success_note_describes_the_cache_not_on_demand_capture() -> None:
    """服务端是"缓存最新一帧"，note 不能说成"按需现抓"（评审第 2 条）。"""
    client, _ = make_client()
    payload = payload_of(get_camera_image(client, camera="head"))
    note = payload["note"].lower()
    assert "newest-frame cache" in note
    assert "on demand" not in note and "captured on demand" not in note
    assert "age_s" in note


def test_frames_available_only_for_client() -> None:
    client, _ = make_client()
    assert frames_available(client) is True
    assert frames_available(None) is False
    assert camera_status(None) == {}


def test_camera_status_exposes_service_view() -> None:
    """``capabilities().cameras`` 要原样带上服务端的现场信息（fps/age/发布者数）。"""
    client, _ = make_client()
    status = camera_status(client)
    assert status["service_available"] is True
    assert status["head"]["available"] is True
    assert status["head"]["fps"] == pytest.approx(9.9)
    assert status["head"]["age_s"] == pytest.approx(0.04)
    assert status["head"]["topic"].endswith("/image_raw/compressed")
    assert status["wrist_left"]["available"] is False
    assert "no publisher" in status["wrist_left"]["detail"]


def test_frame_config_defaults_match_documented_services() -> None:
    config = FrameConfig()
    assert config.frame_service == "/lite_vision/frame/capture"
    assert config.describe_service == "/lite_vision/cameras"
    assert config.timeout_s == 2.0


def test_process_jpeg_still_used_after_service_update() -> None:
    out = process_jpeg(make_jpeg(800, 600), max_width=400)
    assert (out.width, out.height) == (400, 300)


# --- 2026-12-05 联调反馈（Tom / PR #33 评论）-----------------------------
def test_wait_s_default_follows_client_timeout() -> None:
    """``wait_s`` 不给时要跟随配置（``camera_wait_s``），不能写死成 0.5。"""
    transport = FakeTransport()
    client = FrameClient(transport, default_timeout_s=2.0)
    get_camera_image(client, camera="head", wait_s=None)
    assert transport.calls[0]["timeout_s"] == pytest.approx(2.0)


def test_age_uses_epoch_clock_not_monotonic() -> None:
    """ROS header.stamp 是 epoch 秒：用 monotonic 相减会得到 0（早先的 bug）。"""
    import time as _time

    stamp = _time.time() - 0.25
    frame = CapturedFrame(camera="head", data=make_jpeg(320, 240), stamp_s=stamp)
    age = frame.age()
    assert age is not None and 0.2 < age < 2.0


def test_age_is_none_for_foreign_clock_domains() -> None:
    """仿真/单调时钟给的时间戳显著小于 epoch → 返回 None，而不是编造 0。"""
    frame = CapturedFrame(camera="head", data=make_jpeg(64, 64), stamp_s=123.0)
    assert frame.age() is None


def test_capabilities_explains_why_camera_is_unavailable() -> None:
    """``frames is None`` 时不能只给空 dict：要带 service_available=false + 原因。"""
    from service_as_policy import tools as tools_mod

    runtime = _pose_runtime_for_capabilities()
    runtime.frames = None
    runtime.frames_unavailable_reason = "lite_vision_interfaces not found"
    cameras = tools_mod.capabilities(runtime)["cameras"]
    assert cameras["service_available"] is False
    assert "lite_vision_interfaces" in cameras["detail"]
    assert "get_camera_image" not in tools_mod.capabilities(runtime)["tools"]


def _pose_runtime_for_capabilities():
    from dcpolicy.clock import FakeClock
    from dcpolicy.conformance import FakeSink
    from service_as_policy.runtime import AgentRuntime
    from service_as_policy.session import MotionSession
    from service_as_policy.types import PoseTarget

    clock = FakeClock(domain="control")
    session = MotionSession(
        clock=clock,
        read_state=lambda: __import__("numpy").zeros(16),
        read_pose=lambda: {a: PoseTarget(a, (0.3, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0)) for a in ("left", "right")},
    )
    return AgentRuntime(session=session, sink=FakeSink(session.pose_schema, clock=clock), clock=clock)


# --- 2026-12-05 评审第 3 条：waited_s 不能报成"超时预算" ---------------------
def test_waited_s_is_real_elapsed_not_the_budget() -> None:
    """服务 50 ms 就返回时，``waited_s`` 必须≈0.05，而不是 ``wait_s`` 那个 2.0。"""
    import time as _time

    client, transport = make_client()
    original = transport.capture

    def slow_capture(camera, **kwargs):
        _time.sleep(0.05)
        return original(camera, **kwargs)

    transport.capture = slow_capture
    payload = payload_of(get_camera_image(client, camera="head", wait_s=2.0))
    assert payload["ok"] is True
    assert 0.02 <= payload["waited_s"] < 1.0, payload["waited_s"]
    assert payload["waited_s"] != pytest.approx(2.0), "不能把超时预算当成等待时间"


def test_waited_s_is_reported_even_without_a_wait_budget() -> None:
    client, _ = make_client()
    payload = payload_of(get_camera_image(client, camera="head", wait_s=0))
    assert "waited_s" in payload and payload["waited_s"] < 1.0
