"""Agent-facing camera tools (framework-independent).

返回 MCP 内容块列表 ``[text_json, image, ...]``：文本块给人/模型读元数据，
图像块让客户端直接渲染成图。两条约定与其它工具一致：**从不抛异常**，
拒绝时说清"为什么 + 下一步"。

时间口径（容易被读错，写在这里）：``latency_ms`` = 这一次服务往返；``age_s`` = 这一帧离"现在"
多久（可信，服务端缓存帧的年龄）；``waited_s`` = 整个调用**实际**花了多久（不是 ``wait_s`` 预算）。
"""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any, Sequence

from .frames import FrameClient, FrameError
from .images import DEFAULT_MAX_WIDTH, DEFAULT_QUALITY, ImageBackendError, process_jpeg


def _text(payload: dict[str, Any]) -> str:
    """文本块就是 JSON 字符串：MCP 会把 str 自动转成 TextContent（v1/v2 都如此）。"""
    return json.dumps(payload, ensure_ascii=False, default=str)


def _fail(reason: str, *, started: float | None = None, **extra: Any) -> list[Any]:
    """失败载荷。给了 ``started`` 就带上实际耗时——失败时也必须能回答"卡了多久"。"""
    payload: dict[str, Any] = {"ok": False, "reason": reason}
    if started is not None:
        payload["waited_s"] = round(time.monotonic() - started, 3)
    payload.update(extra)
    return [_text(payload)]


def frames_available(frames: Any) -> bool:
    return isinstance(frames, FrameClient)


def camera_status(frames: Any, *, unavailable: str = "") -> dict[str, Any]:
    """给 ``capabilities`` 用的相机摘要：走 ``DescribeCameras``（结果在 client 内缓存 ~2 s）。

    ``frames is None``（视觉服务没接上/类型缺失/被关掉）时**不返回空 dict**：
    带上 ``service_available: False`` 与原因，调用方才能区分"没相机"和"相机服务坏了"。
    """
    if not frames_available(frames):
        if not unavailable:
            return {}
        return {"service_available": False, "cameras": {}, "detail": unavailable}
    described = frames.describe()
    cameras = described.get("cameras") or {}
    payload: dict[str, Any] = dict(cameras)
    payload["service_available"] = bool(described.get("available"))
    detail = described.get("detail")
    if detail:
        payload["detail"] = detail
    return payload


def get_camera_image(
    frames: Any,
    camera: str = "head",
    max_width: int = DEFAULT_MAX_WIDTH,
    quality: int = DEFAULT_QUALITY,
    wait_s: float | None = None,
    rotate_deg: int = 0,
    save_path: str = "",
    *,
    save_root: str | Path | None = None,
) -> list[Any]:
    """Grab the latest frame from one camera (or all three) and return it as an image.

    Purpose:
        Let the agent look at the scene: head camera for the overall workspace, wrist
        cameras for grasp alignment. Each call asks lite_vision's single-frame service
        for one frame per camera (no continuous streaming), then decodes and rescales it.
    Arguments:
        camera: "head", "wrist_left"/"left", "wrist_right"/"right", or "all" for the
            three of them in that order.
        max_width: downscale so the width is at most this many pixels (default 1280, i.e.
            the native 720p frame is passed through unchanged); 0 or negative keeps the
            source width. Images are never upscaled. Pass a smaller value (e.g. 640) to
            save context when full resolution is not needed.
        quality: JPEG quality for the re-encoded frame, 30..95 (default 75).
        wait_s: how long the vision service may wait for a fresh frame, in seconds
            (default from camera_wait_s, typically 2.0). The service caches the newest
            frame of a continuous stream and returns it immediately when it is younger
            than its freshness bound (~0.5 s), so this wait only matters when the stream
            is stalled; a timeout is an error, never an old frame.
        rotate_deg: 0/90/180/270 clockwise. Wrist cameras are mounted sideways, so the
            raw frames look rotated compared with the operator view.
        save_path: optional file name to also write the JPEG to disk (see Limitations
            for the sandbox rule).
    Returns:
        Text block with {ok, camera, images[{camera, age_s, latency_ms, width, height,
        source_width, source_height, bytes, mime, rotate_deg, quality, saved_to}],
        errors[], waited_s} followed by one image block per successfully captured camera.
        waited_s is the real time this call took (not the wait budget).
    Limitations:
        - Each camera is captured by its own service call, so with camera="all" the three
          images are a few hundred milliseconds apart; age_s tells you how old each frame is.
        - Capture needs the vision service and its camera stream to be up: if either is
          down the call fails with the reason (no publisher vs stalled stream) instead of
          returning an old frame. age_s is the real age of the frame you got.
        - The image is re-encoded at reduced size and quality, so metric measurements
          from pixels need the original resolution (pass max_width=0).
        - save_path is confined to the configured camera save directory (or the system
          temp dir); absolute paths outside it are refused.
        - A camera the service reports as unavailable returns an entry in errors instead of
          an image; check capabilities().cameras to see which cameras are actually alive.
    Use this when:
        - Before a grasp (is the object visible, which side is it on) and after a move
          (did the arm arrive where you think).
        - Diagnosing an unexpected motion: look, do not guess from joint numbers alone.
    """
    started_all = time.monotonic()      # 成功与失败都报真实耗时；这里必须在任何 return 之前
    if not frames_available(frames):
        return _fail(
            "Camera tools are not registered on this node: the single-frame vision service "
            "is not wired (set camera_enabled and frame_service / describe_service).",
            started=started_all,
        )
    try:
        canonical = frames.resolve(camera)
    except KeyError as exc:
        return _fail(str(exc), started=started_all)
    try:
        quality = int(quality)
    except (TypeError, ValueError):
        return _fail(f"quality must be an integer, got {quality!r}", started=started_all)
    try:
        wait = frames.default_timeout_s if wait_s is None else max(0.0, float(wait_s))
    except (TypeError, ValueError):
        return _fail(f"wait_s must be a number, got {wait_s!r}", started=started_all)

    if save_root is None:
        save_root = getattr(frames, "save_dir", None)
    targets: Sequence[str] = frames.camera_names() if canonical == "all" else (canonical,)
    images: list[dict[str, Any]] = []
    errors: list[dict[str, Any]] = []
    blocks: list[Any] = []

    for name in targets:
        started = time.monotonic()
        try:
            frame = frames.capture(name, timeout_s=wait, save_file=False, save_path="")
        except FrameError as exc:
            errors.append({"camera": name, "reason": str(exc)})
            continue
        except Exception as exc:  # 传输层意外：不让工具抛异常
            errors.append({"camera": name, "reason": f"{type(exc).__name__}: {exc}"})
            continue
        latency_ms = round((time.monotonic() - started) * 1000.0, 1)
        try:
            processed = process_jpeg(
                frame.data, max_width=max_width, quality=quality, rotate_deg=rotate_deg
            )
        except ImageBackendError as exc:
            return _fail(str(exc), camera=name, started=started_all)
        except ValueError as exc:
            errors.append({"camera": name, "reason": f"cannot process frame: {exc}"})
            continue

        age = frame.age()
        entry: dict[str, Any] = {
            "camera": name,
            "age_s": None if age is None else round(age, 3),
            "latency_ms": latency_ms,
            "width": processed.width,
            "height": processed.height,
            "source_width": processed.source_width,
            "source_height": processed.source_height,
            "bytes": processed.bytes_len,
            "source_bytes": len(frame.data),
            "mime": processed.mime,
            "rotate_deg": processed.rotate_deg,
            "quality": processed.quality,
        }
        if save_path:
            saved, error = _save(processed.data, name, save_path, save_root=save_root)
            if error is not None:
                entry["save_error"] = error
            else:
                entry["saved_to"] = saved
        images.append(entry)
        blocks.append(_image_block(processed.data, processed.mime))

    if not images:
        return _fail(
            "No camera frame available: "
            + "; ".join(f"{e['camera']}: {e['reason']}" for e in errors),
            errors=errors,
            started=started_all,
        )

    payload: dict[str, Any] = {
        "ok": True,
        "camera": canonical,
        "images": images,
        "count": len(images),
        "note": (
            "Frames come from the vision service's newest-frame cache: the cameras stream "
            "continuously and the service keeps only the latest frame, so age_s is the real age "
            "of the picture (no capture was triggered). Each image was downscaled and "
            "re-encoded; pass max_width=0 for the original resolution."
        ),
    }
    if errors:
        payload["errors"] = errors
    # 实际耗时（含所有相机的服务往返与重编码）。请求超时预算是 wait，别把它报成"等过"。
    payload["waited_s"] = round(time.monotonic() - started_all, 3)
    return [_text(payload), *blocks]


def _image_block(data: bytes, mime: str) -> Any:
    from .mcp_compat import image_content

    fmt = mime.split("/", 1)[-1] if "/" in mime else "jpeg"
    return image_content(data, fmt=fmt)


def _save(
    data: bytes,
    camera: str,
    save_path: str,
    *,
    save_root: str | Path | None,
) -> tuple[str | None, str | None]:
    """写盘 + 路径沙箱：只允许落在 save_root / 系统临时目录内。"""
    root = Path(save_root) if save_root else Path(_default_save_root())
    root = root.expanduser().resolve()
    raw = Path(str(save_path)).expanduser()
    if raw.is_absolute() or str(raw).startswith(".."):
        candidate = raw.resolve()
    else:
        candidate = (root / raw).resolve()
    if raw.is_dir() or str(save_path).endswith("/"):
        candidate = candidate / f"{camera}_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
    if candidate.suffix.lower() not in (".jpg", ".jpeg"):
        candidate = candidate.with_suffix(".jpg")
    try:
        candidate.relative_to(root)
    except ValueError:
        return None, (
            f"save_path must stay inside {root} (got {candidate}); "
            "pass a file name instead of an absolute path outside the camera directory"
        )
    try:
        candidate.parent.mkdir(parents=True, exist_ok=True)
        candidate.write_bytes(data)
    except OSError as exc:
        return None, f"cannot write {candidate}: {exc}"
    return str(candidate), None


def _default_save_root() -> Path:
    import tempfile

    return Path(tempfile.gettempdir()) / "lite_mcp_images"
