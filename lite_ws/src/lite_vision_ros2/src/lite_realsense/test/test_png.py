"""零依赖 PNG 写盘与深度彩色化。"""

from __future__ import annotations

import numpy as np
import pytest

from lite_realsense.png import colorize_depth, read_png_header, write_gray16, write_rgb8


def test_gray16_png_header(tmp_path) -> None:
    arr = (np.arange(12, dtype=np.uint16).reshape(3, 4)) * 100
    header = read_png_header(write_gray16(tmp_path / "d.png", arr))
    assert header["width"] == 4 and header["height"] == 3
    assert header["bit_depth"] == 16 and header["color_type"] == 0


def test_gray16_clips_and_needs_2d(tmp_path) -> None:
    arr = np.array([[-5, 70000]], dtype=np.int32)
    write_gray16(tmp_path / "clip.png", arr)
    with pytest.raises(ValueError):
        write_gray16(tmp_path / "bad.png", np.zeros(4, dtype=np.uint16))


def test_rgb8_png_header(tmp_path) -> None:
    img = np.zeros((2, 5, 3), dtype=np.uint8)
    header = read_png_header(write_rgb8(tmp_path / "p.png", img))
    assert (header["width"], header["height"]) == (5, 2)
    assert header["bit_depth"] == 8 and header["color_type"] == 2


def test_colorize_is_deterministic_and_marks_invalid_dark() -> None:
    depth = np.array([[0.5, 2.0, 0.0], [np.nan, 1.0, 3.5]], dtype=np.float32)
    rgb = colorize_depth(depth, min_m=0.1, max_m=3.0)
    assert rgb.shape == (2, 3, 3) and rgb.dtype == np.uint8
    assert tuple(rgb[0, 2]) == (10, 10, 10)  # 0 = 无效
    assert tuple(rgb[1, 0]) == (10, 10, 10)  # NaN = 无效
    # 近处与远处颜色不同
    assert not np.array_equal(rgb[0, 0], rgb[1, 2])
    np.testing.assert_array_equal(rgb, colorize_depth(depth, min_m=0.1, max_m=3.0))


def test_colorize_rejects_bad_range() -> None:
    with pytest.raises(ValueError):
        colorize_depth(np.zeros((2, 2), dtype=np.float32), min_m=1.0, max_m=1.0)


def test_read_png_header_rejects_non_png(tmp_path) -> None:
    bad = tmp_path / "x.png"
    bad.write_bytes(b"not a png")
    with pytest.raises(ValueError, match="不是 PNG"):
        read_png_header(bad)


def test_draw_marker_marks_the_pixel_without_covering_it() -> None:
    from lite_realsense.png import draw_marker

    img = np.zeros((100, 120, 3), dtype=np.uint8)
    out = draw_marker(img, 60, 50, arm_px=10, gap_px=3)
    assert out.shape == img.shape
    # 中心像素保持原样（不被准星遮住）
    assert tuple(out[50, 60]) == (0, 0, 0)
    # 四个方向都有白点
    assert out[50, 60 - 3 - 10].any() and out[50, 60 + 3 + 10].any()
    assert out[50 - 3 - 10, 60].any() and out[50 + 3 + 10, 60].any()
    # 原图未被原地修改
    assert not img.any()


def test_draw_marker_clips_at_borders() -> None:
    from lite_realsense.png import draw_marker

    img = np.zeros((20, 20, 3), dtype=np.uint8)
    out = draw_marker(img, 0, 0, arm_px=8, gap_px=2)  # 左上角不应越界崩溃
    assert out.shape == (20, 20, 3)
