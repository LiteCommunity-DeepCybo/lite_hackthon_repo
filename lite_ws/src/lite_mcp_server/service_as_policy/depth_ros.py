"""深度通道的 ROS 实现（唯一需要 ``lite_vision_interfaces`` 的地方）。

调用方式是**非阻塞语义 + 线程等待**：``call_async`` 之后只等一个 Event，
future 的回调由 ROS 执行器线程触发，因此不会占住 30 Hz 定时器所在的执行器。
工具调用本身跑在 MCP 的 HTTP 线程里，阻塞它最多 ``timeout_s`` 是可接受的。

延迟 import：``lite_vision_interfaces`` 只在真正调用时才导入。这样纯 usb_cam 的部署
（没装视觉的新包）也能正常起这个节点，只是深度工具会返回"服务不可用"。
"""

from __future__ import annotations

import threading
from pathlib import Path
from typing import Any

from .depth import DepthConfig, DepthUnavailable


class RosDepthTransport:
    """把 ``/lite_vision/*/capture`` 服务包装成 :class:`DepthTransport`。"""

    def __init__(self, node: Any, config: DepthConfig) -> None:
        self._node = node
        self.config = config
        self._clients: dict[str, Any] = {}
        self.calls = 0
        self.failures = 0

    # --- 服务调用 -------------------------------------------------------
    def _srv_types(self) -> tuple[Any, Any, Any]:
        try:
            from lite_vision_interfaces.srv import (  # noqa: PLC0415
                CaptureDepth,
                CapturePoints,
                PixelToPoint,
            )
        except Exception as exc:  # 部署没装视觉接口包
            raise DepthUnavailable(
                "lite_vision_interfaces is not installed on this host, so the depth "
                "services cannot be called. Build it from lite_vision_ros2: "
                "colcon build --packages-select lite_vision_interfaces"
            ) from exc
        return CaptureDepth, CapturePoints, PixelToPoint

    def _client(self, service: str, srv_type: Any) -> Any:
        client = self._clients.get(service)
        if client is None:
            client = self._node.create_client(srv_type, service)
            self._clients[service] = client
        return client

    def _call(self, service: str, srv_type: Any, request: Any, timeout_s: float) -> dict[str, Any]:
        client = self._client(service, srv_type)
        if not client.wait_for_service(timeout_sec=min(1.0, max(0.1, timeout_s))):
            raise DepthUnavailable(
                f"depth service {service} is not available: is the RealSense depth node "
                "running? Start it with `ros2 launch lite_realsense realsense_head.launch.py` "
                "(and keep head_camera:=realsense on this node)."
            )
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())  # 回调在执行器线程
        if not done.wait(timeout_s):
            self.failures += 1
            raise TimeoutError(
                f"depth service {service} did not answer within {timeout_s:.1f}s "
                "(the sensor may be busy or the first frame is slow)"
            )
        response = future.result()
        if response is None:
            self.failures += 1
            raise RuntimeError(f"depth service {service} returned no response")
        self.calls += 1
        fields = getattr(response, "get_fields_and_field_types", lambda: {})()
        return {name: getattr(response, name) for name in fields}

    # --- 协议实现 -------------------------------------------------------
    def capture_depth(self, *, timeout_s: float, save_png: bool, save_preview: bool) -> dict[str, Any]:
        CaptureDepth, _, _ = self._srv_types()
        request = CaptureDepth.Request()
        request.timeout_s = float(timeout_s)
        request.save_png = bool(save_png)
        request.save_preview = bool(save_preview)
        request.save_path = ""
        return self._call(self.config.depth_service, CaptureDepth, request, timeout_s)

    def capture_points(self, *, timeout_s: float, voxel_m: float, max_points: int) -> dict[str, Any]:
        _, CapturePoints, _ = self._srv_types()
        request = CapturePoints.Request()
        request.timeout_s = float(timeout_s)
        request.voxel_m = float(voxel_m)
        request.max_points = int(max_points)
        request.save_pcd = True
        request.save_path = ""
        return self._call(self.config.points_service, CapturePoints, request, timeout_s)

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
        _, _, PixelToPoint = self._srv_types()
        request = PixelToPoint.Request()
        request.u = int(u)
        request.v = int(v)
        request.window_px = int(window_px)
        request.search_radius_px = int(search_radius_px)
        request.timeout_s = float(timeout_s)
        request.save_marker = bool(save_marker)
        return self._call(self.config.pixel_service, PixelToPoint, request, timeout_s)

    def read_image(self, path: str) -> bytes:
        """读取服务落盘的预览 PNG；体积/后缀/类型都校验，避免把任意文件读进上下文。"""
        target = Path(path).expanduser()
        if target.suffix.lower() != ".png":
            raise ValueError(f"only .png previews are inlined, got {target.suffix!r}")
        if not target.is_file():
            raise FileNotFoundError(f"preview not found: {target}")
        size = target.stat().st_size
        if size > self.config.max_image_bytes:
            raise ValueError(
                f"preview is {size} bytes > {self.config.max_image_bytes} limit; "
                "reduce the depth resolution or disable inline preview"
            )
        return target.read_bytes()
