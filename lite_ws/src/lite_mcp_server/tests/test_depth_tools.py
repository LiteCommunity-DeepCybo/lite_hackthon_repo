"""深度工具：非 RealSense 的报错文案、服务不可用、成功路径与预览内联。"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest

from service_as_policy.depth import (
    DepthConfig,
    DepthUnavailable,
    depth_payload,
    pixel_point_payload,
    points_payload,
)
from service_as_policy.depth_tools import get_depth_image, get_point_at_pixel

pytestmark = pytest.mark.contract


def payload_of(blocks) -> dict[str, Any]:
    return json.loads(blocks[0])


@dataclass
class FakeTransport:
    """按脚本返回的深度/点云；可注入异常。"""

    config: DepthConfig = field(default_factory=lambda: DepthConfig(head_camera="realsense"))
    depth: dict[str, Any] | None = None
    points: dict[str, Any] | None = None
    depth_error: Exception | None = None
    points_error: Exception | None = None
    pixel: dict[str, Any] | None = None
    pixel_error: Exception | None = None
    preview: bytes = b""
    calls: list[str] = field(default_factory=list)

    def capture_depth(self, *, timeout_s: float, save_png: bool, save_preview: bool) -> dict[str, Any]:
        self.calls.append(f"depth:{timeout_s:g}:{save_png}:{save_preview}")
        if self.depth_error is not None:
            raise self.depth_error
        return self.depth or {}

    def capture_points(self, *, timeout_s: float, voxel_m: float, max_points: int) -> dict[str, Any]:
        self.calls.append(f"points:{timeout_s:g}:{voxel_m:g}:{max_points}")
        if self.points_error is not None:
            raise self.points_error
        return self.points or {}

    def capture_pixel(
        self,
        *,
        u: int,
        v: int,
        window_px: int,
        search_radius_px: int,
        timeout_s: float,
        save_marker: bool,
    ) -> dict[str, Any]:
        self.calls.append(f"pixel:{u},{v}:{window_px}:{search_radius_px}:{timeout_s:g}:{save_marker}")
        if self.pixel_error is not None:
            raise self.pixel_error
        return self.pixel or {}

    def read_image(self, path: str) -> bytes:
        self.calls.append(f"read:{path}")
        return self.preview


def ok_depth(**overrides) -> dict[str, Any]:
    payload = {
        "ok": True,
        "message": "640x480 16UC1 median=1.200m valid=98%",
        "width": 640,
        "height": 480,
        "encoding": "16UC1",
        "frame_id": "camera_color_optical_frame",
        "stamp_s": 1.0,
        "min_m": 0.6,
        "max_m": 1.2,
        "mean_m": 1.16,
        "median_m": 1.2,
        "valid_ratio": 0.98,
        "png_path": "/tmp/depth.png",
        "preview_path": "/tmp/preview.png",
    }
    payload.update(overrides)
    return payload


def ok_points(**overrides) -> dict[str, Any]:
    payload = {
        "ok": True,
        "message": "2864/300800 点 voxel=0.02m",
        "points": 2864,
        "raw_points": 300800,
        "frame_id": "camera_color_optical_frame",
        "pcd_path": "/tmp/points.pcd",
        "min_x": -0.63,
        "max_x": 0.63,
        "min_y": -0.47,
        "max_y": 0.47,
        "min_z": 0.6,
        "max_z": 1.2,
        "centroid_x": -0.013,
        "centroid_y": -0.009,
        "centroid_z": 1.19,
    }
    payload.update(overrides)
    return payload


# --- 非 RealSense：必须是"报错文字"而不是异常/空 ---------------------------
def test_usb_cam_head_is_refused_with_actionable_text() -> None:
    transport = FakeTransport(config=DepthConfig(head_camera="usb_cam"))
    blocks = get_depth_image(transport)
    assert len(blocks) == 1  # 只有文字，没有图
    payload = payload_of(blocks)
    assert payload["ok"] is False
    assert "not a RealSense" in payload["reason"]
    assert payload["head_camera"] == "usb_cam"
    assert "get_camera_image" in payload["hint"]      # 指向替代工具
    assert "head_camera:=realsense" in payload["hint"]  # 指向怎么改
    assert transport.calls == []  # 根本不该去调服务


def test_missing_transport_is_refused() -> None:
    payload = payload_of(get_depth_image(None))
    assert payload["ok"] is False
    assert "not wired" in payload["reason"]


# --- 服务侧失败 -------------------------------------------------------------
def test_service_unavailable_becomes_text() -> None:
    transport = FakeTransport(depth_error=DepthUnavailable("depth service X is not available"))
    payload = payload_of(get_depth_image(transport))
    assert payload["ok"] is False
    assert "not available" in payload["reason"]
    assert payload["depth_service"] == "/lite_vision/depth/capture"


def test_service_rejection_passes_the_reason_through() -> None:
    transport = FakeTransport(depth={"ok": False, "message": "2.0s 内没等到深度帧"})
    payload = payload_of(get_depth_image(transport))
    assert payload["ok"] is False
    assert "2.0s 内没等到深度帧" in payload["reason"]
    assert "realsense_head.launch.py" in payload["hint"]


def test_unexpected_exception_is_reported_not_raised() -> None:
    transport = FakeTransport(depth_error=RuntimeError("boom"))
    payload = payload_of(get_depth_image(transport))
    assert payload["ok"] is False
    assert "RuntimeError: boom" in payload["reason"]


# --- 成功路径 ---------------------------------------------------------------
def test_depth_success_returns_stats_and_preview_image() -> None:
    transport = FakeTransport(depth=ok_depth(), preview=b"\x89PNG\r\n\x1a\nfake")
    blocks = get_depth_image(transport)
    payload = payload_of(blocks)
    assert payload["ok"] is True
    assert payload["camera"] == "head" and payload["driver"] == "realsense"
    assert payload["depth"]["median_m"] == 1.2
    assert payload["depth"]["valid_ratio"] == 0.98
    assert payload["depth"]["preview_path"] == "/tmp/preview.png"
    assert len(blocks) == 2  # 文本 + 预览图
    assert "points" not in payload


def test_inline_preview_can_be_turned_off() -> None:
    transport = FakeTransport(depth=ok_depth(), preview=b"\x89PNG")
    blocks = get_depth_image(transport, inline_preview=False)
    assert len(blocks) == 1
    assert not any(call.startswith("read:") for call in transport.calls)


def test_preview_read_failure_keeps_the_statistics() -> None:
    class BrokenRead(FakeTransport):
        def read_image(self, path: str) -> bytes:
            raise FileNotFoundError(f"gone: {path}")

    transport = BrokenRead(depth=ok_depth())
    blocks = get_depth_image(transport)
    payload = payload_of(blocks)
    assert payload["ok"] is True
    assert "preview_error" in payload
    assert len(blocks) == 1


def test_include_points_adds_cloud_summary() -> None:
    transport = FakeTransport(depth=ok_depth(), points=ok_points())
    payload = payload_of(get_depth_image(transport, include_points=True, voxel_m=0.02))
    assert payload["points"]["points"] == 2864
    assert payload["points"]["raw_points"] == 300800
    assert payload["points"]["bbox_m"]["min_z"] == 0.6
    assert payload["points"]["centroid_m"] == [-0.013, -0.009, 1.19]
    assert "points:8:0.02:0" in transport.calls  # timeout 取节点默认 8s


def test_points_failure_does_not_invalidate_the_depth() -> None:
    transport = FakeTransport(depth=ok_depth(), points_error=RuntimeError("cloud boom"))
    payload = payload_of(get_depth_image(transport, include_points=True))
    assert payload["ok"] is True
    assert "points_error" in payload
    assert "cloud boom" in payload["points_error"]


def test_points_rejection_is_surfaced_separately() -> None:
    transport = FakeTransport(depth=ok_depth(), points={"ok": False, "message": "没等到相机内参"})
    payload = payload_of(get_depth_image(transport, include_points=True))
    assert payload["ok"] is True
    assert "没等到相机内参" in payload["points_error"]


# --- 参数与配置 -------------------------------------------------------------
def test_defaults_come_from_the_config() -> None:
    transport = FakeTransport(
        config=DepthConfig(head_camera="realsense", timeout_s=3.5, save_png=False, save_preview=False),
        depth=ok_depth(),
    )
    get_depth_image(transport)
    assert transport.calls[0] == "depth:3.5:False:False"


def test_explicit_timeout_and_voxel_win() -> None:
    transport = FakeTransport(depth=ok_depth(), points=ok_points())
    get_depth_image(transport, include_points=True, timeout_s=9.0, voxel_m=0.05)
    assert transport.calls[0] == "depth:9:True:True"
    assert transport.calls[1] == "points:9:0.05:0"


@pytest.mark.parametrize("bad", ["side_cam", "", "REALSENSE_2"])
def test_config_rejects_unknown_head_cameras(bad: str) -> None:
    with pytest.raises(ValueError):
        DepthConfig(head_camera=bad)


def test_config_rejects_non_positive_timeout() -> None:
    with pytest.raises(ValueError):
        DepthConfig(timeout_s=0)


def test_config_accepts_realsense_case_insensitively() -> None:
    assert DepthConfig(head_camera="RealSense").is_realsense is True


# --- 摘要裁剪 ---------------------------------------------------------------
def test_depth_payload_drops_empty_fields() -> None:
    summary = depth_payload({"width": 640, "preview_path": "", "png_path": None, "min_m": 0.5})
    assert summary == {"width": 640, "min_m": 0.5}


def test_points_payload_without_box_is_still_valid() -> None:
    summary = points_payload({"points": 10, "frame_id": "camera_depth_optical_frame"})
    assert summary == {"points": 10, "frame_id": "camera_depth_optical_frame"}


def test_fake_transport_satisfies_the_protocol(tmp_path: Path) -> None:
    from service_as_policy.depth import DepthTransport

    assert isinstance(FakeTransport(), DepthTransport)


# --- 单像素 → 三维点 --------------------------------------------------------
def ok_pixel(**overrides) -> dict[str, Any]:
    payload = {
        "ok": True,
        "message": "(322, 241) depth=0.842m xyz=(-0.010, 0.004, 0.842)m valid_px=9 spread=0.003m",
        "u": 322,
        "v": 241,
        "used_u": 322,
        "used_v": 241,
        "depth_m": 0.842,
        "x": -0.0103,
        "y": 0.0041,
        "z": 0.842,
        "frame_id": "camera_color_optical_frame",
        "stamp_s": 2.0,
        "valid_pixels": 9,
        "spread_m": 0.003,
        "width": 640,
        "height": 480,
        "marker_path": "/tmp/pixel_322_241.png",
    }
    payload.update(overrides)
    return payload


def test_pixel_tool_refuses_usb_cam_head() -> None:
    transport = FakeTransport(config=DepthConfig(head_camera="usb_cam"))
    payload = payload_of(get_point_at_pixel(transport, u=10, v=10))
    assert payload["ok"] is False
    assert "not a RealSense" in payload["reason"]
    assert "head_camera:=realsense" in payload["hint"]
    assert transport.calls == []


def test_pixel_tool_reports_number_with_camera_frame_convention() -> None:
    transport = FakeTransport(pixel=ok_pixel(), preview=b"\x89PNG")
    blocks = get_point_at_pixel(transport, u=322, v=241, window_px=3)
    payload = payload_of(blocks)
    assert payload["ok"] is True
    point = payload["point"]
    assert point["depth_m"] == 0.842
    assert (point["x"], point["y"], point["z"]) == (-0.0103, 0.0041, 0.842)
    assert point["frame_id"] == "camera_color_optical_frame"
    assert point["valid_pixels"] == 9
    assert "x right" in payload["note"]           # 坐标系约定必须写清
    assert "active IR stereo" in payload["note"]  # 传感器原理与失效场景
    assert len(blocks) == 2  # 文本 + 标记预览


def test_pixel_tool_flags_below_reliable_range() -> None:
    transport = FakeTransport(pixel=ok_pixel(depth_m=0.18, z=0.18))
    payload = payload_of(get_point_at_pixel(transport, u=100, v=100))
    assert payload["ok"] is True
    assert "below the D435i reliable minimum" in payload["note"]


def test_pixel_tool_mentions_nearest_valid_pixel_when_searched() -> None:
    transport = FakeTransport(pixel=ok_pixel(u=100, v=100, used_u=104, used_v=101))
    payload = payload_of(get_point_at_pixel(transport, u=100, v=100, search_radius_px=8))
    assert "nearest valid pixel (104, 101)" in payload["note"]
    assert "pixel:100,100:1:8:8:True" in transport.calls


def test_pixel_tool_warns_about_mixed_surface() -> None:
    transport = FakeTransport(pixel=ok_pixel(spread_m=0.05))
    payload = payload_of(get_point_at_pixel(transport, u=10, v=10))
    assert "edge between two surfaces" in payload["note"]


def test_pixel_tool_passes_rejection_reason_through() -> None:
    transport = FakeTransport(pixel={"ok": False, "message": "像素 (10, 10) 附近没有有效深度"})
    payload = payload_of(get_point_at_pixel(transport, u=10, v=10))
    assert payload["ok"] is False
    assert "没有有效深度" in payload["reason"]
    assert "search_radius_px" in payload["hint"]


def test_pixel_tool_handles_unavailable_service() -> None:
    transport = FakeTransport(pixel_error=DepthUnavailable("pixel service not available"))
    payload = payload_of(get_point_at_pixel(transport, u=1, v=2))
    assert payload["ok"] is False
    assert payload["pixel_service"] == "/lite_vision/pixel/point"


def test_pixel_tool_preview_failure_keeps_the_numbers() -> None:
    class BrokenRead(FakeTransport):
        def read_image(self, path: str) -> bytes:
            raise FileNotFoundError(path)

    transport = BrokenRead(pixel=ok_pixel())
    payload = payload_of(get_point_at_pixel(transport, u=322, v=241))
    assert payload["ok"] is True
    assert "preview_error" in payload
    assert payload["point"]["depth_m"] == 0.842


def test_pixel_payload_drops_empty_fields() -> None:
    summary = pixel_point_payload({"u": 1, "v": 2, "marker_path": "", "depth_m": None, "z": 0.9})
    assert summary == {"u": 1, "v": 2, "z": 0.9}
