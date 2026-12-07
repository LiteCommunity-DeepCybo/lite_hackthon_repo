"""零依赖 PNG 写盘 + 深度彩色化。

为什么自己写：机器人上的 ROS Python 环境不一定有 Pillow/OpenCV，而深度落盘只需要
"16 位灰度"和"8 位彩色预览"两种图。用 zlib + struct 直接拼 PNG，避免为了存一张图
在部署机上多装一个包。
"""

from __future__ import annotations

import struct
import zlib
from pathlib import Path

import numpy as np


def _chunk(tag: bytes, payload: bytes) -> bytes:
    return (
        struct.pack(">I", len(payload))
        + tag
        + payload
        + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)
    )


def _write_png(path: str | Path, width: int, height: int, bit_depth: int, color_type: int, rows: list[bytes]) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    ihdr = struct.pack(">IIBBBBB", width, height, bit_depth, color_type, 0, 0, 0)
    raw = b"".join(b"\x00" + row for row in rows)  # 每行 filter type 0
    target.write_bytes(
        b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, 6)) + _chunk(b"IEND", b"")
    )
    return target


def write_gray16(path: str | Path, array: np.ndarray) -> Path:
    """写 16 位灰度 PNG（PNG 规定 16 位为**大端**）。"""
    arr = np.asarray(array)
    if arr.ndim != 2:
        raise ValueError(f"灰度图必须是二维，收到 shape={arr.shape}")
    data = np.clip(arr, 0, 65535).astype(">u2")
    rows = [data[row].tobytes() for row in range(data.shape[0])]
    return _write_png(path, data.shape[1], data.shape[0], 16, 0, rows)


def write_rgb8(path: str | Path, array: np.ndarray) -> Path:
    """写 8 位 RGB PNG（``(H, W, 3)`` uint8）。"""
    arr = np.asarray(array)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"RGB 图必须是 (H, W, 3)，收到 shape={arr.shape}")
    data = np.clip(arr, 0, 255).astype(np.uint8)
    rows = [data[row].tobytes() for row in range(data.shape[0])]
    return _write_png(path, data.shape[1], data.shape[0], 8, 2, rows)


# 深度预览用的固定色带（蓝→青→绿→黄→红），近处暖色符合直觉。
_STOPS = np.array(
    [
        [0.00, 49, 54, 149],
        [0.25, 69, 117, 180],
        [0.50, 116, 173, 209],
        [0.75, 254, 224, 144],
        [1.00, 215, 48, 39],
    ],
    dtype=float,
)


def colorize_depth(depth_m: np.ndarray, *, min_m: float, max_m: float) -> np.ndarray:
    """把米制深度映射成 8 位 RGB；无效像素（<=0 或超量程）染成近黑。"""
    arr = np.asarray(depth_m, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError(f"深度图必须是二维，收到 shape={arr.shape}")
    if max_m <= min_m:
        raise ValueError(f"量程非法：min={min_m} max={max_m}")
    span = np.clip((arr - min_m) / (max_m - min_m), 0.0, 1.0)
    span = np.nan_to_num(span, nan=0.0, posinf=1.0, neginf=0.0)
    out = np.zeros(arr.shape + (3,), dtype=np.uint8)
    t = _STOPS[:, 0]
    for channel in range(3):
        values = np.interp(span, t, _STOPS[:, channel + 1])
        out[..., channel] = values.astype(np.uint8)
    invalid = ~np.isfinite(arr) | (arr <= 0.0)
    out[invalid] = (10, 10, 10)
    return out


def read_png_header(path: str | Path) -> dict[str, int]:
    """只解析 IHDR：给测试与排障用（不依赖图像库）。"""
    data = Path(path).read_bytes()
    if not data.startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("不是 PNG 文件")
    length, tag = struct.unpack(">I4s", data[8:16])
    if tag != b"IHDR":
        raise ValueError(f"缺少 IHDR，收到 {tag!r}")
    width, height, bit_depth, color_type = struct.unpack(">IIBB", data[16:26])
    return {
        "width": int(width),
        "height": int(height),
        "bit_depth": int(bit_depth),
        "color_type": int(color_type),
        "ihdr_len": int(length),
    }


def draw_marker(
    rgb: np.ndarray,
    u: int,
    v: int,
    *,
    arm_px: int = 12,
    gap_px: int = 4,
    color: tuple[int, int, int] = (255, 255, 255),
    outline: tuple[int, int, int] = (0, 0, 0),
) -> np.ndarray:
    """在图上画一个"留空中心"的十字准星（中心像素不被遮挡，便于核对）。

    纯 numpy 实现：只画四条短线，每侧带 1 像素黑色描边，保证在任何底色上都看得见。
    """
    out = np.array(rgb, copy=True)
    height, width = out.shape[0], out.shape[1]
    u, v = int(u), int(v)

    def paint(x: int, y: int, rgb_color: tuple[int, int, int]) -> None:
        if 0 <= x < width and 0 <= y < height:
            out[y, x] = rgb_color

    segments = [
        ((u - gap_px - arm_px, v), (u - gap_px, v)),
        ((u + gap_px, v), (u + gap_px + arm_px, v)),
        ((u, v - gap_px - arm_px), (u, v - gap_px)),
        ((u, v + gap_px), (u, v + gap_px + arm_px)),
    ]
    for (x0, y0), (x1, y1) in segments:
        for step in range(0, int(arm_px) + 1):
            if x0 != x1:
                x = x0 + step if x0 < x1 else x0 - step
                for dy in (-1, 0, 1):  # 描边 + 主色
                    paint(x, y0 + dy, outline if dy else color)
            else:
                y = y0 + step if y0 < y1 else y0 - step
                for dx in (-1, 0, 1):
                    paint(x0 + dx, y, outline if dx else color)
    # 1 像素方框标出中心，方便肉眼对齐
    for du, dv in ((-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)):
        paint(u + du, v + dv, color)
    return out
