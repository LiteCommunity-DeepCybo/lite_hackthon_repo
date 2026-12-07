"""图像处理：解码 → 旋转 → 等比缩小 → 重新编码 JPEG。

为什么要在服务端做：单帧服务给的是 **720p（1280x720）原生 MJPEG**，默认**按原样**交给模型
（``DEFAULT_MAX_WIDTH = 1280`` 只是"不超过 720p 宽"的上限，不会放大）。
需要省 token 时调用方显式传更小的 ``max_width``（例如 640 ≈ 1/4 像素量，或 480）；
需要细节时传 ``0``（原尺寸）。**只缩不放**：放大不会增加信息，只会多花 token。

依赖 Pillow（``pillow>=10``）。缺依赖时给出可行动的报错，而不是在 import 期崩掉整个节点。
"""

from __future__ import annotations

import io
from dataclasses import dataclass

DEFAULT_MAX_WIDTH = 1280   # 默认就是 720p 宽；不放大
DEFAULT_QUALITY = 75
MIN_QUALITY = 30
MAX_QUALITY = 95


class ImageBackendError(RuntimeError):
    """Pillow 不可用——部署问题，报错要能直接照着修。"""


@dataclass(frozen=True)
class ProcessedImage:
    data: bytes
    mime: str
    width: int
    height: int
    source_width: int
    source_height: int
    rotate_deg: int
    quality: int

    @property
    def bytes_len(self) -> int:
        return len(self.data)


def process_jpeg(
    data: bytes,
    *,
    max_width: int | None = DEFAULT_MAX_WIDTH,
    quality: int = DEFAULT_QUALITY,
    rotate_deg: int = 0,
) -> ProcessedImage:
    """Decode → rotate → scale down (never up) → re-encode as JPEG."""
    if not data:
        raise ValueError("empty image payload")
    Image = _pil_image()
    quality = int(quality)
    if not (MIN_QUALITY <= quality <= MAX_QUALITY):
        raise ValueError(f"quality must be within [{MIN_QUALITY}, {MAX_QUALITY}], got {quality}")
    rotate_deg = _normalise_rotation(rotate_deg)

    try:
        with Image.open(io.BytesIO(data)) as img:
            img = img.convert("RGB")
            source_w, source_h = img.size
            if rotate_deg:
                img = img.rotate(-rotate_deg % 360, expand=True)  # PIL 逆时针为正
            if max_width is not None and int(max_width) > 0:
                limit = int(max_width)
                if img.width > limit:
                    ratio = limit / float(img.width)
                    target = (max(1, limit), max(1, int(round(img.height * ratio))))
                    img = img.resize(target, Image.LANCZOS)
            buffer = io.BytesIO()
            img.save(buffer, format="JPEG", quality=quality, optimize=False)
            return ProcessedImage(
                data=buffer.getvalue(),
                mime="image/jpeg",
                width=img.width,
                height=img.height,
                source_width=source_w,
                source_height=source_h,
                rotate_deg=rotate_deg,
                quality=quality,
            )
    except ValueError:
        raise
    except Exception as exc:  # 解码失败 = 不是 JPEG / 数据被截断
        raise ValueError(f"cannot decode image payload ({len(data)} bytes): {exc}") from exc


def jpeg_size(data: bytes) -> tuple[int, int] | None:
    """只读文件头拿尺寸（status 里用，避免整帧解码）；失败返回 None。"""
    try:
        Image = _pil_image()
        with Image.open(io.BytesIO(data)) as img:
            return int(img.width), int(img.height)
    except Exception:
        return None


def _pil_image():
    try:
        from PIL import Image  # noqa: PLC0415 - 延迟导入，缺依赖时报错可控

        return Image
    except Exception as exc:  # pragma: no cover - 部署问题
        raise ImageBackendError(
            "Pillow is required for camera images: pip install 'pillow>=10'"
        ) from exc


def _normalise_rotation(deg: int) -> int:
    try:
        value = int(deg) % 360
    except (TypeError, ValueError) as exc:
        raise ValueError(f"rotate_deg must be an integer, got {deg!r}") from exc
    if value % 90:
        raise ValueError(f"rotate_deg must be a multiple of 90, got {deg}")
    return value
