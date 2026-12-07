"""深度/点云数学：无需 ROS、无需相机。"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from lite_realsense.depthmath import (
    Intrinsics,
    pixel_point,
    bounds,
    depth_stats,
    deproject,
    dtype_for_encoding,
    image_to_array,
    limit_points,
    output_paths,
    points_from_pointcloud2,
    to_metres,
    voxel_downsample,
    write_pcd_ascii,
)


def make_depth() -> np.ndarray:
    """米制：1 m 处一面墙 + 一个空洞 + 一个超量程点。"""
    arr = np.full((4, 6), 1.0, dtype=np.float32)
    arr[0, 0] = 0.0  # 无效
    arr[1, 1] = 5.0  # 超量程（> max_range_m）
    return arr


# --- 单位换算与统计 ---------------------------------------------------------
def test_uint16_millimetres_become_metres() -> None:
    raw = np.array([[1000, 2000]], dtype=np.uint16)
    metres = to_metres(raw, depth_scale_m=0.001)
    assert metres.dtype == np.float32
    assert metres[0, 0] == pytest.approx(1.0)
    assert metres[0, 1] == pytest.approx(2.0)


def test_float_depth_is_passthrough_and_sanitised() -> None:
    raw = np.array([[0.5, -1.0, np.inf, np.nan]], dtype=np.float32)
    metres = to_metres(raw)
    assert metres[0, 0] == pytest.approx(0.5)
    assert np.all(metres[0, 1:] == 0.0)


def test_depth_stats_ignore_invalid_and_out_of_range() -> None:
    stats = depth_stats(make_depth(), min_range_m=0.05, max_range_m=3.0)
    assert stats.valid_pixels == 22  # 24 - 空洞 - 超量程
    assert stats.min_m == pytest.approx(1.0)
    assert stats.max_m == pytest.approx(1.0)
    assert 0.0 < stats.valid_ratio < 1.0


def test_depth_stats_on_all_invalid_returns_zero_not_nan() -> None:
    stats = depth_stats(np.zeros((3, 3), dtype=np.float32))
    assert stats.valid_pixels == 0
    assert stats.median_m == 0.0 and not np.isnan(stats.median_m)


def test_depth_stats_rejects_bad_range() -> None:
    with pytest.raises(ValueError):
        depth_stats(make_depth(), min_range_m=2.0, max_range_m=1.0)


def test_depth_stats_requires_2d() -> None:
    with pytest.raises(ValueError):
        depth_stats(np.zeros(5, dtype=np.float32))


# --- Image 解码 -------------------------------------------------------------
def test_image_to_array_respects_row_padding() -> None:
    arr = np.arange(12, dtype=np.uint16).reshape(2, 6)
    padded = b"".join(arr[i].tobytes() + b"\x00\x00" for i in range(2))
    msg = SimpleNamespace(height=2, width=6, step=14, encoding="16UC1", data=padded)
    assert np.array_equal(image_to_array(msg), arr)


def test_encoding_to_dtype() -> None:
    assert dtype_for_encoding("16UC1") == np.dtype(np.uint16)
    assert dtype_for_encoding("32FC1") == np.dtype(np.float32)
    with pytest.raises(ValueError, match="不支持的深度编码"):
        dtype_for_encoding("rgb8")


# --- 反投影 -----------------------------------------------------------------
def test_deproject_centre_pixel_lands_on_optical_axis() -> None:
    intr = Intrinsics(fx=100.0, fy=100.0, cx=3.0, cy=2.0, width=6, height=4)
    depth = np.full((4, 6), 0.0, dtype=np.float32)
    depth[2, 3] = 2.0  # 正中心（cx=3, cy=2）→ 像素中心 3.5/2.5 有 0.5 偏移
    pts = deproject(depth, intr)
    assert pts.shape == (1, 3)
    assert pts[0, 2] == pytest.approx(2.0)
    # 像素中心偏移 0.5 后，x/y 各为 0.5 * z / f
    assert pts[0, 0] == pytest.approx(0.5 * 2.0 / 100.0, abs=1e-6)
    assert pts[0, 1] == pytest.approx(0.5 * 2.0 / 100.0, abs=1e-6)


def test_deproject_filters_out_of_range_and_strides() -> None:
    intr = Intrinsics(fx=50.0, fy=50.0, cx=1.0, cy=1.0, width=4, height=4)
    depth = np.full((4, 4), 1.0, dtype=np.float32)
    full = deproject(depth, intr, min_range_m=0.1, max_range_m=2.0)
    strided = deproject(depth, intr, min_range_m=0.1, max_range_m=2.0, stride=2)
    assert full.shape == (16, 3)
    assert strided.shape == (4, 3)


def test_deproject_empty_when_nothing_valid() -> None:
    intr = Intrinsics(fx=1.0, fy=1.0, cx=0.0, cy=0.0, width=2, height=2)
    assert deproject(np.zeros((2, 2), dtype=np.float32), intr).shape == (0, 3)


def test_intrinsics_from_camera_info_requires_k() -> None:
    info = SimpleNamespace(k=[100, 0, 2, 0, 100, 2, 0, 0, 1], width=4, height=4)
    intr = Intrinsics.from_camera_info(info)
    assert (intr.fx, intr.fy, intr.cx, intr.cy) == (100.0, 100.0, 2.0, 2.0)
    with pytest.raises(ValueError):
        Intrinsics.from_camera_info(SimpleNamespace(k=[1, 2]))


# --- 下采样 / 抽稀 / 包围盒 -------------------------------------------------
def test_voxel_downsample_collapses_to_centroids() -> None:
    pts = np.array([[0.0, 0.0, 0.0], [0.004, 0.0, 0.0], [0.5, 0.5, 0.5]], dtype=np.float32)
    down = voxel_downsample(pts, 0.01)
    assert down.shape[0] == 2
    np.testing.assert_allclose(sorted(down[:, 0].tolist()), [0.002, 0.5], atol=1e-6)


def test_voxel_zero_is_noop() -> None:
    pts = np.zeros((5, 3), dtype=np.float32)
    assert voxel_downsample(pts, 0.0).shape[0] == 5


def test_limit_points_keeps_spatial_spread() -> None:
    pts = np.arange(30, dtype=np.float32).reshape(10, 3)
    limited = limit_points(pts, 4)
    assert limited.shape[0] <= 4
    assert limited[-1, 0] > pts[0, 0]  # 不是只取前 N 个


def test_bounds_and_centroid() -> None:
    pts = np.array([[0.0, 0.0, 1.0], [2.0, 4.0, 3.0]], dtype=np.float32)
    box = bounds(pts)
    assert box is not None
    assert (box["min_x"], box["max_x"]) == (0.0, 2.0)
    assert (box["min_z"], box["max_z"]) == (1.0, 3.0)
    assert (box["centroid_x"], box["centroid_y"], box["centroid_z"]) == (1.0, 2.0, 2.0)
    assert bounds(np.zeros((0, 3), dtype=np.float32)) is None


# --- PCD 写盘 ---------------------------------------------------------------
def test_write_pcd_ascii_header_and_points(tmp_path) -> None:
    pts = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    path = write_pcd_ascii(tmp_path / "cloud.pcd", pts, frame_id="camera_color_optical_frame")
    text = path.read_text()
    assert "FIELDS x y z" in text
    assert "POINTS 2" in text
    assert "DATA ascii" in text
    assert "# frame_id camera_color_optical_frame" in text
    assert "4.000000 5.000000 6.000000" in text


def test_output_paths_resolution(tmp_path) -> None:
    named = output_paths("", str(tmp_path), "depth", default_ext=".png")
    assert named.parent == tmp_path and named.suffix == ".png" and "depth" in named.name
    as_file = output_paths(str(tmp_path / "x.png"), str(tmp_path), "depth", default_ext=".png")
    assert as_file == tmp_path / "x.png"
    as_dir = output_paths(str(tmp_path / "sub"), str(tmp_path), "depth", default_ext=".png")
    assert as_dir.parent == tmp_path / "sub"


# --- PointCloud2 ------------------------------------------------------------
def make_cloud(points: np.ndarray) -> SimpleNamespace:
    return SimpleNamespace(
        width=points.shape[0],
        height=1,
        point_step=12,
        fields=[SimpleNamespace(name=n, offset=i * 4, datatype=7) for i, n in enumerate("xyz")],
        data=points.astype("<f4").tobytes(),
    )


def test_points_from_pointcloud2_reads_xyz() -> None:
    pts = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], dtype=np.float32)
    out = points_from_pointcloud2(make_cloud(pts))
    np.testing.assert_allclose(out, pts)


def test_points_from_pointcloud2_drops_nan() -> None:
    pts = np.array([[1.0, 2.0, np.nan], [4.0, 5.0, 6.0]], dtype=np.float32)
    out = points_from_pointcloud2(make_cloud(pts))
    assert out.shape == (1, 3)


def test_points_from_pointcloud2_reports_missing_fields() -> None:
    bad = SimpleNamespace(width=1, height=1, point_step=8, fields=[], data=b"\x00" * 8)
    with pytest.raises(ValueError, match="缺少字段"):
        points_from_pointcloud2(bad)


# --- 回归：ROS 消息里的 array 不能参与 `or` 判空 ---------------------------
def test_intrinsics_accepts_ndarray_k() -> None:
    """CameraInfo.k 在 rclpy 里是 array/ndarray：用 `k or []` 会抛 ValueError。"""
    info = SimpleNamespace(k=np.array([600.0, 0, 320, 0, 600, 240, 0, 0, 1]), width=640, height=480)
    intr = Intrinsics.from_camera_info(info)
    assert (intr.fx, intr.cx) == (600.0, 320.0)


def test_points_from_pointcloud2_accepts_ndarray_fields() -> None:
    fields = np.array([SimpleNamespace(name=n, offset=i * 4, datatype=7) for i, n in enumerate("xyz")], dtype=object)
    pts = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    msg = SimpleNamespace(width=1, height=1, point_step=12, fields=fields, data=pts.astype("<f4").tobytes())
    out = points_from_pointcloud2(msg)
    np.testing.assert_allclose(out, pts)


def test_image_to_array_accepts_ndarray_data() -> None:
    arr = np.arange(3, dtype="<u2")
    msg = SimpleNamespace(height=1, width=3, step=6, encoding="16UC1", data=np.frombuffer(arr.tobytes(), dtype=np.uint8))
    assert np.array_equal(image_to_array(msg), arr.reshape(1, 3))


# --- 单像素 → 三维点 --------------------------------------------------------
INTR = Intrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0, width=640, height=480)


def test_pixel_point_maps_centre_to_optical_axis() -> None:
    depth = np.full((480, 640), 2.0, dtype=np.float32)
    point = pixel_point(depth, INTR, 320, 240)
    assert point.depth_m == pytest.approx(2.0)
    # 像素中心 (320.5, 240.5) 相对主点 (320, 240) 各偏 0.5 px
    assert point.x == pytest.approx(0.5 * 2.0 / 600.0, abs=1e-6)
    assert point.y == pytest.approx(0.5 * 2.0 / 600.0, abs=1e-6)
    assert point.z == point.depth_m
    assert point.valid_pixels == 1
    assert point.searched is False


def test_pixel_point_reflects_pixel_position() -> None:
    depth = np.full((480, 640), 1.0, dtype=np.float32)
    left = pixel_point(depth, INTR, 100, 240)
    right = pixel_point(depth, INTR, 500, 240)
    top = pixel_point(depth, INTR, 320, 100)
    bottom = pixel_point(depth, INTR, 320, 400)
    assert left.x < 0 < right.x          # x 向右
    assert top.y < 0 < bottom.y          # y 向下（光学坐标系）
    assert left.z == pytest.approx(1.0)


def test_pixel_point_window_takes_median_and_reports_spread() -> None:
    depth = np.full((20, 20), 1.0, dtype=np.float32)
    depth[9:12, 9:12] = 1.2  # 只有 4 个像素落在 1.2 上
    point = pixel_point(depth, INTR, 11, 11, window_px=3)  # 窗口跨过边界 → 混合
    assert point.valid_pixels == 9
    assert 1.0 <= point.depth_m <= 1.2
    assert point.spread_m > 0.0  # 混合窗口的离散度应当非零


def test_pixel_point_even_window_is_rounded_up_to_odd() -> None:
    depth = np.full((20, 20), 1.0, dtype=np.float32)
    point = pixel_point(depth, INTR, 10, 10, window_px=4)
    assert point.valid_pixels == 25  # 4 → 5，5x5

def test_pixel_point_out_of_bounds_is_rejected() -> None:
    depth = np.full((480, 640), 1.0, dtype=np.float32)
    with pytest.raises(ValueError, match="越界"):
        pixel_point(depth, INTR, 640, 10)
    with pytest.raises(ValueError, match="越界"):
        pixel_point(depth, INTR, 10, 480)


def test_pixel_point_without_valid_depth_explains_why() -> None:
    depth = np.full((480, 640), 0.0, dtype=np.float32)
    with pytest.raises(ValueError, match="没有有效深度"):
        pixel_point(depth, INTR, 320, 240)


def test_pixel_point_searches_for_nearest_valid_pixel() -> None:
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[240, 330] = 1.5  # 主点右侧 10 px 才有回波
    point = pixel_point(depth, INTR, 320, 240, search_radius_px=20)
    assert point.searched is True
    assert (point.used_u, point.used_v) == (330, 240)
    assert point.depth_m == pytest.approx(1.5)
    assert point.u == 320 and point.v == 240  # 请求的像素仍然如实回显


def test_pixel_point_search_without_candidates_still_fails() -> None:
    depth = np.zeros((480, 640), dtype=np.float32)
    with pytest.raises(ValueError, match="没有有效深度"):
        pixel_point(depth, INTR, 320, 240, search_radius_px=5)


def test_pixel_point_ignores_out_of_range_depths() -> None:
    depth = np.full((480, 640), 0.01, dtype=np.float32)  # 比 min_range 还近
    with pytest.raises(ValueError, match="没有有效深度"):
        pixel_point(depth, INTR, 320, 240)
    depth = np.full((480, 640), 9.0, dtype=np.float32)  # 超量程
    with pytest.raises(ValueError, match="没有有效深度"):
        pixel_point(depth, INTR, 320, 240)


def test_pixel_point_rejects_bad_intrinsics() -> None:
    bad = Intrinsics(fx=0.0, fy=600.0, cx=320.0, cy=240.0, width=640, height=480)
    with pytest.raises(ValueError, match="内参非法"):
        pixel_point(np.full((480, 640), 1.0, dtype=np.float32), bad, 320, 240)
