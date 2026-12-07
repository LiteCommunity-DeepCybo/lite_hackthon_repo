"""深度通道的传输抽象（无 ROS 依赖）。

为什么要有这一层：MCP 工具必须能在**没有 ROS、没有相机**的机器上被测试，
而真实实现要调 ``lite_vision_interfaces`` 的服务（只有 ROS 环境才有）。

所以：

* ``DepthConfig``   —— 部署配置（头部是不是 RealSense、服务名、超时）
* ``DepthTransport``—— 工具只依赖这个协议；测试用假实现
* ``depth_tools``   —— 工具语义与返回格式，可独立测试

真实实现见 ``depth_ros.py``（延迟 import ROS 依赖）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

HEADS = ("usb_cam", "realsense")


class DepthUnavailable(RuntimeError):
    """深度服务不在（驱动没起 / lite_realsense 没起 / 服务名不匹配）。

    单独一个异常类型是为了让工具层给出"照着重启"的文案，而不是包一层通用失败。
    """


@dataclass(frozen=True)
class DepthConfig:
    """头部相机形态与深度服务配置。"""

    head_camera: str = "usb_cam"
    depth_service: str = "/lite_vision/depth/capture"
    points_service: str = "/lite_vision/points/capture"
    pixel_service: str = "/lite_vision/pixel/point"
    timeout_s: float = 8.0
    save_png: bool = True
    save_preview: bool = True
    max_image_bytes: int = 5 * 1024 * 1024

    def __post_init__(self) -> None:
        head = str(self.head_camera or "").strip().lower()
        if head not in HEADS:
            raise ValueError(f"head_camera 必须是 {HEADS} 之一，收到 {self.head_camera!r}")
        object.__setattr__(self, "head_camera", head)
        if self.timeout_s <= 0:
            raise ValueError(f"timeout_s 必须为正，收到 {self.timeout_s!r}")

    @property
    def is_realsense(self) -> bool:
        return self.head_camera == "realsense"


@runtime_checkable
class DepthTransport(Protocol):
    """工具需要的全部能力；实现方负责 ROS/网络细节。"""

    config: DepthConfig

    def capture_depth(self, *, timeout_s: float, save_png: bool, save_preview: bool) -> dict[str, Any]:
        """返回 ``{ok, message, width, height, encoding, frame_id, stamp_s, min_m, max_m,
        mean_m, median_m, valid_ratio, png_path, preview_path}``。"""

    def capture_points(self, *, timeout_s: float, voxel_m: float, max_points: int) -> dict[str, Any]:
        """返回 ``{ok, message, points, raw_points, frame_id, pcd_path, bbox...}``。"""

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
        """单个像素 → 三维点。返回 ``{ok, message, u, v, used_u, used_v, depth_m,
        x, y, z, frame_id, stamp_s, valid_pixels, spread_m, width, height,
        marker_path}``。"""

    def read_image(self, path: str) -> bytes:
        """读取服务落盘的 PNG（用于内联给模型）；实现方必须做路径/体积校验。"""


def depth_payload(response: dict[str, Any]) -> dict[str, Any]:
    """把服务响应裁剪成工具返回用的深度摘要（去掉 None/0 噪声字段）。"""
    keys = (
        "width",
        "height",
        "encoding",
        "frame_id",
        "stamp_s",
        "min_m",
        "max_m",
        "mean_m",
        "median_m",
        "valid_ratio",
        "png_path",
        "preview_path",
    )
    return {key: response.get(key) for key in keys if response.get(key) not in (None, "")}


#: D435i 的可靠测距下限（手册 ~0.3 m）。低于它的读数可能存在，但不可信。
RELIABLE_MIN_M = 0.30


def pixel_point_payload(response: dict[str, Any]) -> dict[str, Any]:
    """单像素结果裁剪：坐标 + 置信度 + 是否发生了搜索。"""
    keys = (
        "u",
        "v",
        "used_u",
        "used_v",
        "depth_m",
        "x",
        "y",
        "z",
        "frame_id",
        "stamp_s",
        "valid_pixels",
        "spread_m",
        "width",
        "height",
        "marker_path",
    )
    return {key: response.get(key) for key in keys if response.get(key) not in (None, "")}


def points_payload(response: dict[str, Any]) -> dict[str, Any]:
    """点云摘要：点数 + 包围盒/质心 + PCD 路径。"""
    payload: dict[str, Any] = {
        key: response.get(key)
        for key in ("points", "raw_points", "frame_id", "pcd_path")
        if response.get(key) not in (None, "")
    }
    box = {
        key: response.get(key)
        for key in ("min_x", "max_x", "min_y", "max_y", "min_z", "max_z")
        if response.get(key) not in (None, "")
    }
    if box:
        payload["bbox_m"] = box
    centroid = [response.get(f"centroid_{axis}") for axis in ("x", "y", "z")]
    if all(value is not None for value in centroid):
        payload["centroid_m"] = [round(float(value), 4) for value in centroid]
    return payload
