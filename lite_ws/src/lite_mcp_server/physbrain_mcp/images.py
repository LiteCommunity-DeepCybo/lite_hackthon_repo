"""图像输入与标注输出。

两条硬约定：

1. **输入只认两种形式**：base64（裸串或 ``data:image/...;base64,`` URI）或落在
   ``image_allow_dir`` 里的本地路径。不接受任意路径——否则"看图的工具"就变成任意文件读取。
2. **输出统一 JPEG**：MCP 客户端渲染稳定，体积可控；标注图质量固定 90。

模型输入会先等比缩到 ``max_width``（默认 1280）：Grounding 精度吃分辨率，
但 4K 图会让视觉 token 数量爆炸，1280 是这两者的折中。

本服务只输出**点**，所以这里只有 ``annotate_point``。
"""

from __future__ import annotations

import base64
import io
import pathlib
import re
from typing import Any

from PIL import Image, ImageDraw, ImageFont

DEFAULT_MAX_WIDTH = 1280
JPEG_QUALITY = 90
_DATA_URI = re.compile(r"^data:image/[a-zA-Z0-9.+-]+;base64,", re.IGNORECASE)


class ImageError(ValueError):
    """输入图像不合法（路径越界、太大、解不开）。调用方转成 ok:false。"""


def resolve_image(
    image_base64: str = "",
    image_path: str = "",
    *,
    allow_dir: str | pathlib.Path = "/tmp",
    max_mb: float = 12.0,
) -> tuple[bytes, str]:
    """把工具入参变成图像字节。返回 ``(bytes, source_label)``。"""
    b64 = (image_base64 or "").strip()
    pth = (image_path or "").strip()
    if b64 and pth:
        raise ImageError("give either image_base64 or image_path, not both")
    if not b64 and not pth:
        raise ImageError(
            "no image: pass image_base64 (raw base64 or a data: URI) or image_path "
            "(a file inside the configured image_allow_dir)"
        )

    if b64:
        payload = _DATA_URI.sub("", b64)
        try:
            data = base64.b64decode(payload, validate=True)
        except Exception as exc:
            raise ImageError(f"image_base64 is not valid base64: {exc}") from exc
        label = "base64"
    else:
        root = pathlib.Path(allow_dir).resolve()
        candidate = pathlib.Path(pth).expanduser()
        if not candidate.is_absolute():
            candidate = root / candidate
        try:
            resolved = candidate.resolve()
        except OSError as exc:
            raise ImageError(f"image_path cannot be resolved: {exc}") from exc
        if root not in resolved.parents and resolved != root:
            raise ImageError(
                f"image_path is outside image_allow_dir ({root}); "
                "copy the file there or pass image_base64 instead"
            )
        if not resolved.is_file():
            raise ImageError(f"image_path is not a file: {resolved}")
        data = resolved.read_bytes()
        label = str(resolved)

    limit = int(max_mb * 1024 * 1024)
    if len(data) > limit:
        raise ImageError(
            f"image is {len(data)/1048576:.1f} MB, over the {max_mb:.1f} MB limit; "
            "downscale it before sending"
        )
    if not data:
        raise ImageError("image is empty")
    return data, label


def load_image(data: bytes) -> Image.Image:
    """解成 RGB。解不开就报 ImageError（不把 PIL 的异常漏给模型）。"""
    try:
        img = Image.open(io.BytesIO(data))
        return img.convert("RGB")
    except Exception as exc:
        raise ImageError(f"cannot decode image ({type(exc).__name__}: {exc})") from exc


def encode_for_model(img: Image.Image, max_width: int = DEFAULT_MAX_WIDTH) -> tuple[bytes, tuple[int, int]]:
    """等比缩到 ``max_width`` 以内并编码成 JPEG。返回 ``(bytes, (w, h))``。

    ``max_width <= 0`` 保持原尺寸（点指精度要求高时用，代价是更慢）。
    """
    w, h = img.size
    if max_width > 0 and w > max_width:
        nh = max(1, round(h * max_width / w))
        img = img.resize((max_width, nh), Image.LANCZOS)
        w, h = img.size
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=JPEG_QUALITY)
    return buf.getvalue(), (w, h)


def _font(size: int) -> Any:
    for path in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
    ):
        try:
            return ImageFont.truetype(path, size)
        except Exception:
            continue
    return ImageFont.load_default()


def _encode(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=JPEG_QUALITY)
    return buf.getvalue()


def annotate_point(img: Image.Image, x: float, y: float, label: str = "", radius: int = 14) -> bytes:
    """在图上画出点指结果：白边红圈 + 十字准星 + 标签。"""
    out = img.copy()
    d = ImageDraw.Draw(out)
    for width, color in ((4, (255, 255, 255)), (2, (220, 30, 30))):
        d.ellipse([x - radius, y - radius, x + radius, y + radius], outline=color, width=width)
    span = radius + 12
    d.line([x - span, y, x + span, y], fill=(220, 30, 30), width=2)
    d.line([x, y - span, x, y + span], fill=(220, 30, 30), width=2)
    d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(220, 30, 30))
    if label:
        f = _font(17)
        tx, ty = x + span + 6, y - radius - 8
        if tx > out.width - 200:
            tx = x - span - 190
        box = d.textbbox((tx, ty), label, font=f)
        d.rectangle([box[0] - 5, box[1] - 4, box[2] + 5, box[3] + 4], fill=(0, 0, 0))
        d.text((tx, ty), label, fill=(255, 235, 59), font=f)
    return _encode(out)


def annotate_boxes(img: Image.Image, items: list[dict[str, Any]]) -> bytes:
    """在图上画框（预研分支用）。每项含 ``label`` 与像素坐标 ``x1,y1,x2,y2``。"""
    out = img.copy()
    d = ImageDraw.Draw(out)
    palette = [(230, 40, 40), (30, 160, 60), (40, 110, 230)]
    f = _font(16)
    for i, it in enumerate(items):
        color = palette[i % len(palette)]
        d.rectangle([it["x1"], it["y1"], it["x2"], it["y2"]], outline=color, width=3)
        text = str(it.get("label", ""))
        if text:
            box = d.textbbox((it["x1"], it["y1"]), text, font=f)
            d.rectangle([box[0] - 4, box[1] - 3, box[2] + 4, box[3] + 3], fill=color)
            d.text((it["x1"], it["y1"]), text, fill=(255, 255, 255), font=f)
    return _encode(out)
