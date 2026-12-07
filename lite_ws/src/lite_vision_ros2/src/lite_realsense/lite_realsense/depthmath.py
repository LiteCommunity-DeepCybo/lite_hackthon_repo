"""深度/点云数学：全部纯 numpy，无 ROS 依赖（便于单测）。

约定：
* 深度单位一律**米**；16UC1 常见以毫米存储，由调用方给 ``depth_scale_m`` 换算。
* 反投影用针孔模型，像素中心在 ``(u + 0.5, v + 0.5)``，与 librealsense/OpenCV 一致。
* 输出的点顺序不保证，调用方若需要有序点云请自己保留索引。
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class DepthStats:
    min_m: float
    max_m: float
    mean_m: float
    median_m: float
    valid_ratio: float
    valid_pixels: int

    def as_dict(self) -> dict[str, float | int]:
        return {
            "min_m": round(self.min_m, 4),
            "max_m": round(self.max_m, 4),
            "mean_m": round(self.mean_m, 4),
            "median_m": round(self.median_m, 4),
            "valid_ratio": round(self.valid_ratio, 4),
            "valid_pixels": self.valid_pixels,
        }


def to_metres(depth: np.ndarray, *, depth_scale_m: float = 0.001) -> np.ndarray:
    """把原始深度数组换算成米（float32），非有限值置 0。"""
    arr = np.asarray(depth)
    if arr.ndim != 2:
        raise ValueError(f"深度图必须是二维，收到 shape={arr.shape}")
    if arr.dtype == np.uint16 or np.issubdtype(arr.dtype, np.integer):
        metres = arr.astype(np.float32) * float(depth_scale_m)
    else:
        metres = arr.astype(np.float32)
    metres[~np.isfinite(metres)] = 0.0
    metres[metres < 0] = 0.0
    return metres


def depth_stats(depth_m: np.ndarray, *, min_range_m: float = 0.05, max_range_m: float = 3.0) -> DepthStats:
    """统计落在量程内的有效深度；全无效时返回 0 而不是 NaN。"""
    arr = np.asarray(depth_m, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError(f"深度图必须是二维，收到 shape={arr.shape}")
    if max_range_m <= min_range_m:
        raise ValueError(f"量程非法：min={min_range_m} max={max_range_m}")
    valid = arr[(arr >= min_range_m) & (arr <= max_range_m)]
    total = int(arr.size)
    if valid.size == 0:
        return DepthStats(0.0, 0.0, 0.0, 0.0, 0.0, 0)
    return DepthStats(
        min_m=float(valid.min()),
        max_m=float(valid.max()),
        mean_m=float(valid.mean()),
        median_m=float(np.median(valid)),
        valid_ratio=float(valid.size / total) if total else 0.0,
        valid_pixels=int(valid.size),
    )


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_camera_info(cls, msg: object) -> Intrinsics:
        raw_k = getattr(msg, "k", None)
        k = [] if raw_k is None else [float(v) for v in raw_k]
        if len(k) < 9:
            raise ValueError("camera_info.k 长度不足 9")
        return cls(
            fx=float(k[0]),
            fy=float(k[4]),
            cx=float(k[2]),
            cy=float(k[5]),
            width=int(getattr(msg, "width", 0)),
            height=int(getattr(msg, "height", 0)),
        )


def deproject(
    depth_m: np.ndarray,
    intrinsics: Intrinsics,
    *,
    min_range_m: float = 0.05,
    max_range_m: float = 3.0,
    stride: int = 1,
) -> np.ndarray:
    """深度图 → 相机坐标系下的 ``(N, 3)`` 点（米）。"""
    arr = np.asarray(depth_m, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError(f"深度图必须是二维，收到 shape={arr.shape}")
    step = max(1, int(stride))
    if step > 1:
        arr = arr[::step, ::step]
    if arr.size == 0:
        return np.zeros((0, 3), dtype=np.float32)
    height, width = arr.shape
    v, u = np.nonzero((arr >= min_range_m) & (arr <= max_range_m))
    if u.size == 0:
        return np.zeros((0, 3), dtype=np.float32)
    z = arr[v, u]
    # 像素中心偏移 0.5：与 librealsense 的 deprojection 一致
    x = (u.astype(np.float32) + 0.5 - intrinsics.cx) * z / intrinsics.fx
    y = (v.astype(np.float32) + 0.5 - intrinsics.cy) * z / intrinsics.fy
    points = np.stack([x, y, z], axis=1).astype(np.float32)
    _ = (height, width)
    return points


def voxel_downsample(points: np.ndarray, voxel_m: float) -> np.ndarray:
    """体素下采样：每个体素用**质心**代表，保留几何位置而不是随手抽一个点。"""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    voxel = float(voxel_m)
    if voxel <= 0 or pts.shape[0] == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    sums = np.zeros((counts.size, 3), dtype=np.float64)
    np.add.at(sums, inverse, pts)
    centroids = (sums / counts[:, None]).astype(np.float32)
    return centroids


def limit_points(points: np.ndarray, max_points: int) -> np.ndarray:
    """超过上限时按均匀步长抽稀（保持空间分布，不是只取前 N 个）。"""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    limit = int(max_points)
    if limit <= 0 or pts.shape[0] <= limit:
        return pts
    step = int(np.ceil(pts.shape[0] / limit))
    return pts[::step]


def bounds(points: np.ndarray) -> dict[str, float] | None:
    """包围盒与质心（相机坐标系，米）；空点云返回 None。"""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if pts.shape[0] == 0:
        return None
    lo = pts.min(axis=0)
    hi = pts.max(axis=0)
    centroid = pts.mean(axis=0)
    return {
        "min_x": round(float(lo[0]), 4),
        "max_x": round(float(hi[0]), 4),
        "min_y": round(float(lo[1]), 4),
        "max_y": round(float(hi[1]), 4),
        "min_z": round(float(lo[2]), 4),
        "max_z": round(float(hi[2]), 4),
        "centroid_x": round(float(centroid[0]), 4),
        "centroid_y": round(float(centroid[1]), 4),
        "centroid_z": round(float(centroid[2]), 4),
    }


def write_pcd_ascii(path: str | Path, points: np.ndarray, *, frame_id: str = "") -> Path:
    """写 PCD v0.7（ASCII, xyz），不引入 open3d/pcl 依赖。"""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "# .PCD v0.7 - Point Cloud Data file format",
        "VERSION 0.7",
        "FIELDS x y z",
        "SIZE 4 4 4",
        "TYPE F F F",
        "COUNT 1 1 1",
        f"WIDTH {pts.shape[0]}",
        "HEIGHT 1",
        "VIEWPOINT 0 0 0 1 0 0 0",
        f"POINTS {pts.shape[0]}",
        "DATA ascii",
    ]
    if frame_id:
        header.insert(1, f"# frame_id {frame_id}")
    with target.open("w", encoding="ascii") as handle:
        handle.write("\n".join(header) + "\n")
        if pts.shape[0]:
            np.savetxt(handle, pts, fmt="%.6f")
    return target


def output_paths(save_path: str, save_dir: str, suffix: str, *, default_ext: str) -> Path:
    """服务里的 ``save_path`` → 真实路径。

    * 空 → ``<save_dir>/<时间戳>_<suffix><ext>``
    * 以目标扩展名结尾 → 当作文件，原样使用
    * 其它 → 当作目录，在里面自动命名
    """
    stamp = time.strftime("%Y%m%d_%H%M%S")
    name = f"{stamp}_{suffix}{default_ext}"
    if not save_path:
        return Path(save_dir).expanduser() / name
    target = Path(save_path).expanduser()
    if target.suffix.lower() == default_ext.lower():
        return target
    return target / name


# PointCloud2 的 datatype 编码（sensor_msgs/PointField）
_PF_FLOAT32 = 7
_PF_FLOAT64 = 8


def points_from_pointcloud2(msg: object) -> np.ndarray:
    """``sensor_msgs/PointCloud2`` → ``(N,3)`` 点（只取 x/y/z，支持 float32/64）。

    用鸭子类型（只读属性）实现，方便用假对象做单测；不依赖 ROS 运行时。
    """
    raw_fields = getattr(msg, "fields", None)
    fields = [] if raw_fields is None else list(raw_fields)
    by_name = {str(getattr(f, "name", "")): f for f in fields}
    missing = [axis for axis in ("x", "y", "z") if axis not in by_name]
    if missing:
        raise ValueError(f"点云缺少字段 {missing}")
    count = int(getattr(msg, "width", 0)) * int(getattr(msg, "height", 1))
    point_step = int(getattr(msg, "point_step", 0))
    if count <= 0 or point_step <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    raw = _read_binary(msg)
    if raw.size < count * point_step:
        raise ValueError(f"点云数据长度不足：{raw.size} < {count * point_step}")
    out = np.zeros((count, 3), dtype=np.float32)
    for index, axis in enumerate(("x", "y", "z")):
        field = by_name[axis]
        offset = int(getattr(field, "offset", 0))
        datatype = int(getattr(field, "datatype", _PF_FLOAT32))
        dtype = np.dtype("<f4") if datatype == _PF_FLOAT32 else np.dtype("<f8")
        view = raw[offset : offset + count * point_step].view(dtype)
        out[:, index] = view[:: point_step // dtype.itemsize][:count]
    finite = np.all(np.isfinite(out), axis=1)
    return out[finite].astype(np.float32)


def _read_binary(msg: object) -> np.ndarray:
    data = getattr(msg, "data", None)
    if data is None:
        return np.zeros(0, dtype=np.uint8)
    return np.frombuffer(bytes(data), dtype=np.uint8)


def dtype_for_encoding(encoding: str) -> np.dtype:
    """ROS Image 编码 → numpy dtype（只覆盖深度常见编码）。"""
    enc = (encoding or "").upper()
    if enc.startswith("16U") or enc == "MONO16":
        return np.dtype(np.uint16)
    if enc.startswith("32F"):
        return np.dtype(np.float32)
    if enc.startswith("8U"):
        return np.dtype(np.uint8)
    raise ValueError(f"不支持的深度编码 {encoding!r}（支持 16UC1/32FC1/8UC1）")


def image_to_array(msg: object) -> np.ndarray:
    """``sensor_msgs/Image`` → 二维 numpy（行优先，按 msg.step 处理 padding）。"""
    height = int(getattr(msg, "height", 0))
    width = int(getattr(msg, "width", 0))
    step = int(getattr(msg, "step", 0))
    dtype = dtype_for_encoding(str(getattr(msg, "encoding", "")))
    data = getattr(msg, "data", None)
    raw = np.frombuffer(bytes(data) if data is not None else b"", dtype=np.uint8)
    if height <= 0 or width <= 0:
        raise ValueError(f"图像尺寸非法：{width}x{height}")
    row_bytes = width * dtype.itemsize
    if step and step != row_bytes:
        # 行有 padding：按 step 切开，只取每行前 row_bytes
        rows = [raw[i * step : i * step + row_bytes] for i in range(height)]
        raw = np.frombuffer(b"".join(rows), dtype=np.uint8)
    arr = raw[: height * row_bytes].view(dtype).reshape(height, width)
    return arr


# --- 单像素 → 三维点 -------------------------------------------------------
@dataclass(frozen=True)
class PixelPoint:
    """一个像素的深度与三维位置（相机光学坐标系，米）。"""

    u: int
    v: int
    used_u: int
    used_v: int
    depth_m: float
    x: float
    y: float
    z: float
    valid_pixels: int
    spread_m: float
    searched: bool

    def as_dict(self) -> dict[str, float | int | bool]:
        return {
            "u": self.u,
            "v": self.v,
            "used_u": self.used_u,
            "used_v": self.used_v,
            "depth_m": round(self.depth_m, 4),
            "x": round(self.x, 5),
            "y": round(self.y, 5),
            "z": round(self.z, 5),
            "valid_pixels": self.valid_pixels,
            "spread_m": round(self.spread_m, 4),
            "searched": self.searched,
        }


def pixel_point(
    depth_m: np.ndarray,
    intrinsics: Intrinsics,
    u: int,
    v: int,
    *,
    window_px: int = 1,
    search_radius_px: int = 0,
    min_range_m: float = 0.05,
    max_range_m: float = 3.0,
) -> PixelPoint:
    """取一个像素的深度并反投影成三维点。

    抗噪与搜索策略：
    * ``window_px`` 邻域取**中值**深度（中值比均值抗飞点）；
    * 邻域内没有有效深度时，若给了 ``search_radius_px``，就在该半径内按欧氏距离
      由近到远找**最近的**有效像素（同一物体的边缘常常会有空洞）；
    * 结果里带 ``spread_m``：邻域深度标准差，用来判断这个点是不是踩在斜面上。
    """
    arr = np.asarray(depth_m, dtype=np.float32)
    if arr.ndim != 2:
        raise ValueError(f"深度图必须是二维，收到 shape={arr.shape}")
    height, width = arr.shape
    u, v = int(u), int(v)
    if not (0 <= u < width) or not (0 <= v < height):
        raise ValueError(f"像素 ({u}, {v}) 越界：深度图是 {width}x{height}")
    if intrinsics.fx <= 0 or intrinsics.fy <= 0:
        raise ValueError(f"内参非法：fx={intrinsics.fx} fy={intrinsics.fy}")

    window = max(1, int(window_px))
    if window % 2 == 0:
        window += 1  # 只接受奇数边长，保证窗口以该像素为中心
    half = window // 2
    u0, u1 = max(0, u - half), min(width, u + half + 1)
    v0, v1 = max(0, v - half), min(height, v + half + 1)
    patch = arr[v0:v1, u0:u1]
    valid_mask = (patch >= min_range_m) & (patch <= max_range_m)
    valid_pixels = int(valid_mask.sum())

    used_u, used_v = u, v
    searched = False
    if valid_pixels == 0 and int(search_radius_px) > 0:
        used_u, used_v = _nearest_valid(arr, u, v, int(search_radius_px), min_range_m, max_range_m)
        searched = True
        radius = max(1, half)
        patch = arr[
            max(0, used_v - radius) : min(height, used_v + radius + 1),
            max(0, used_u - radius) : min(width, used_u + radius + 1),
        ]
        valid_mask = (patch >= min_range_m) & (patch <= max_range_m)
        valid_pixels = int(valid_mask.sum())

    if valid_pixels == 0:
        raise ValueError(
            f"像素 ({u}, {v}) 附近没有有效深度（D435i 对透明/镜面/纯黑表面和强光会测不到）；"
            "可换一个点，或增大 window_px / search_radius_px"
        )

    values = patch[valid_mask]
    depth = float(np.median(values))
    spread = float(np.std(values))
    x = (float(used_u) + 0.5 - intrinsics.cx) * depth / intrinsics.fx
    y = (float(used_v) + 0.5 - intrinsics.cy) * depth / intrinsics.fy
    return PixelPoint(
        u=u,
        v=v,
        used_u=used_u,
        used_v=used_v,
        depth_m=depth,
        x=x,
        y=y,
        z=depth,
        valid_pixels=valid_pixels,
        spread_m=spread,
        searched=searched,
    )


def _nearest_valid(
    arr: np.ndarray,
    u: int,
    v: int,
    radius: int,
    min_range_m: float,
    max_range_m: float,
) -> tuple[int, int]:
    """在半径内找欧氏距离最近的有效像素（返回原像素表示没找到）。"""
    height, width = arr.shape
    radius = max(1, int(radius))
    u0, u1 = max(0, u - radius), min(width, u + radius + 1)
    v0, v1 = max(0, v - radius), min(height, v + radius + 1)
    patch = arr[v0:v1, u0:u1]
    mask = (patch >= min_range_m) & (patch <= max_range_m)
    if not mask.any():
        return u, v
    rows, cols = np.nonzero(mask)
    rows = rows + v0
    cols = cols + u0
    dist = (rows - v) ** 2 + (cols - u) ** 2
    best = int(np.argmin(dist))
    return int(cols[best]), int(rows[best])
