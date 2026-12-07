"""单帧服务的 ROS 传输层：``CaptureFrame`` / ``DescribeCameras`` 客户端。

要点：

* **不在 30 Hz 执行器上阻塞**：用 ``call_async`` + ``threading.Event`` 等结果，
  绝不 ``spin_until_future_complete``（那会把整条控制环卡住）；
* **srv 类型懒加载**：``lite_vision_interfaces`` 还没部署时，import 这里不会炸，
  只有真正要用的时候才返回可行动的报错，节点据此**不注册**取图工具（不谎报有相机）。
"""

from __future__ import annotations

import json
import threading
from typing import Any, Mapping

from .frames import DEFAULT_DESCRIBE_SERVICE, DEFAULT_FRAME_SERVICE, FrameConfig, FrameError

#: 包**没有**部署时的提示
MISSING_INTERFACES_HINT = (
    "lite_vision_interfaces is not installed: the single-frame camera service is not deployed. "
    "Build/link lite_vision_ros2 (package lite_vision_interfaces) or disable camera_enabled."
)
#: 包**在**但版本旧（没有这两个 srv）时的提示——处置办法不同，别混成一句
STALE_INTERFACES_HINT = (
    "lite_vision_interfaces is installed but too old: it has no CaptureFrame/DescribeCameras "
    "services. Update the lite_vision_ros2 checkout (they ship with the single-frame vision "
    "service), rebuild, and re-source the overlay; or disable camera_enabled."
)


def import_hint(exc: BaseException) -> str:
    """按"缺包 / 包太旧"选提示（纯函数，便于单测）。

    * ``ModuleNotFoundError(name='lite_vision_interfaces')`` → 包根本没装；
    * ``ImportError: cannot import name 'CaptureFrame'`` → 包装了但版本旧（真的遇到过）；
    * ``ModuleNotFoundError(name='lite_vision_interfaces.srv')`` → 装了但没编 srv。
    """
    name = str(getattr(exc, "name", "") or "")
    if isinstance(exc, ModuleNotFoundError) and name in ("", "lite_vision_interfaces"):
        return MISSING_INTERFACES_HINT
    return STALE_INTERFACES_HINT


def srv_types() -> tuple[Any, Any]:
    """返回 ``(CaptureFrame, DescribeCameras)``；缺失时抛 :class:`FrameError`。"""
    try:
        from lite_vision_interfaces.srv import CaptureFrame, DescribeCameras  # noqa: PLC0415
    except Exception as exc:  # 部署问题：给可行动的提示，而不是 ImportError 堆栈
        raise FrameError(f"{import_hint(exc)} ({type(exc).__name__}: {exc})") from exc
    return CaptureFrame, DescribeCameras


def srv_types_available() -> tuple[bool, str]:
    """布尔 + 原因，供节点在启动时决定是否注册相机工具。"""
    try:
        srv_types()
        return True, ""
    except FrameError as exc:
        return False, str(exc)


class RosFrameTransport:
    """把两个服务包装成 :class:`~service_as_policy.frames.FrameTransport`。"""

    def __init__(self, node: Any, config: FrameConfig | None = None) -> None:
        self._node = node
        self._config = config or FrameConfig()
        self._capture_client = None
        self._describe_client = None
        self._lock = threading.Lock()
        self.requests = 0
        self.failures = 0

    # --- 内部 -----------------------------------------------------------
    def _clients(self) -> tuple[Any, Any]:
        with self._lock:
            if self._capture_client is None or self._describe_client is None:
                CaptureFrame, DescribeCameras = srv_types()
                self._capture_client = self._node.create_client(
                    CaptureFrame, self._config.frame_service or DEFAULT_FRAME_SERVICE
                )
                self._describe_client = self._node.create_client(
                    DescribeCameras, self._config.describe_service or DEFAULT_DESCRIBE_SERVICE
                )
            return self._capture_client, self._describe_client

    def _call(self, client: Any, request: Any, timeout_s: float, service: str) -> Any:
        """非阻塞调用：``call_async`` + Event；超时抛 :class:`FrameError`。"""
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=min(1.0, max(0.0, timeout_s))):
                raise FrameError(f"{service} not available (is lite_frame_service running?)")
        done = threading.Event()
        box: dict[str, Any] = {}

        def _cb(future: Any) -> None:
            try:
                box["reply"] = future.result()
            except Exception as exc:  # noqa: BLE001 - 回调里不能抛
                box["error"] = exc
            finally:
                done.set()

        client.call_async(request).add_done_callback(_cb)
        if not done.wait(timeout=max(0.1, float(timeout_s))):
            raise FrameError(f"{service} did not answer within {timeout_s:.1f} s")
        if "error" in box:
            exc = box["error"]
            raise FrameError(f"{service} failed: {type(exc).__name__}: {exc}")
        return box["reply"]

    # --- FrameTransport -------------------------------------------------
    def capture(
        self, camera: str, *, timeout_s: float, save_file: bool = False, save_path: str = ""
    ) -> Mapping[str, Any]:
        CaptureFrame, _ = srv_types()
        client, _ = self._clients()
        request = CaptureFrame.Request()
        request.camera = str(camera)
        request.timeout_s = float(timeout_s)
        request.save_file = bool(save_file)
        request.save_path = str(save_path or "")
        self.requests += 1
        try:
            reply = self._call(
                client, request, timeout_s + 0.5, self._config.frame_service or DEFAULT_FRAME_SERVICE
            )
        except FrameError:
            self.failures += 1
            raise
        return {
            "ok": bool(reply.ok),
            "message": str(reply.message or ""),
            "camera": str(getattr(reply, "camera", camera) or camera),
            "width": int(getattr(reply, "width", 0) or 0),
            "height": int(getattr(reply, "height", 0) or 0),
            "encoding": str(getattr(reply, "encoding", "jpeg") or "jpeg"),
            "frame_id": str(getattr(reply, "frame_id", "") or ""),
            "stamp_s": float(getattr(reply, "stamp_s", 0.0) or 0.0) or None,
            "image": bytes(getattr(reply, "image", b"") or b""),
            "saved_path": str(getattr(reply, "saved_path", "") or ""),
        }

    def describe(self) -> Mapping[str, Any]:
        _, DescribeCameras = srv_types()
        _, client = self._clients()
        reply = self._call(
            client,
            DescribeCameras.Request(),
            max(0.5, float(self._config.timeout_s)),
            self._config.describe_service or DEFAULT_DESCRIBE_SERVICE,
        )
        raw = getattr(reply, "cameras_json", "") or "{}"
        try:
            cameras = json.loads(raw) if isinstance(raw, str) else dict(raw)
        except Exception:
            cameras = {}
        if isinstance(cameras, list):  # 也接受数组形式：[{name, available, ...}]
            cameras = {str(item.get("name", i)): item for i, item in enumerate(cameras)}
        return {
            "ok": bool(reply.ok),
            "message": str(getattr(reply, "message", "") or ""),
            "cameras": cameras if isinstance(cameras, dict) else {},
        }
