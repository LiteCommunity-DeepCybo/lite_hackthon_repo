"""从 ``lite_vision_ros2`` 的 usb_cam 配置生成 ``CameraSpec``。

你们现有做法：``camera_selector`` 负责把 /dev/video* 分配给 head / wrist_left /
wrist_right，每个相机用一份 usb_cam params YAML（``image_width/image_height/
framerate/frame_id/camera_name/camera_info_url``），并**只发压缩图**
（``publish_raw: false`` → ``image_raw/compressed``）。

所以分辨率读 params YAML 就够了，不需要在线订阅 ``camera_info``（那份 YAML 里的
内参目前是全 0 的占位，等真正标定后再从这里读内参）。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

from dcpolicy.errors import SchemaError
from dcpolicy.schema import CameraSpec

JPEG = "jpeg"
RAW = "raw"


def load_camera_selection(path: str | Path) -> dict[str, str]:
    """``camera_selection.yaml`` → ``{role: namespace}``（role ∈ head/wrist_left/wrist_right）。"""
    import yaml

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    params = _ros_params(data, "camera_selector")
    roles = {}
    for key, value in params.items():
        if key.endswith("_namespace"):
            roles[key.removesuffix("_namespace")] = str(value)
    return roles


def load_camera_spec(
    params_path: str | Path,
    *,
    name: str,
    encoding: str = JPEG,
) -> CameraSpec:
    import yaml

    data = yaml.safe_load(Path(params_path).read_text(encoding="utf-8"))
    params = _ros_params(data)
    try:
        width = int(params["image_width"])
        height = int(params["image_height"])
    except KeyError as exc:
        raise SchemaError(f"{params_path} 缺少 {exc}（usb_cam params 必填）") from exc
    return CameraSpec(
        name=name,
        height=height,
        width=width,
        encoding=encoding,
        frame_id=str(params.get("frame_id", "")),
    )


def build_camera_specs(
    params_files: Mapping[str, str | Path],
    *,
    encoding: str = JPEG,
) -> tuple[CameraSpec, ...]:
    return tuple(
        load_camera_spec(path, name=name, encoding=encoding) for name, path in params_files.items()
    )


def _ros_params(data: Any, node: str | None = None) -> dict[str, Any]:
    """兼容 ``/**`` 通配与具名节点两种写法。"""
    if not isinstance(data, dict):
        raise SchemaError("YAML 顶层必须是映射")
    if node is not None and node in data:
        return dict(data[node]["ros__parameters"])
    for key, value in data.items():
        if isinstance(value, dict) and "ros__parameters" in value and (key == "/**" or node is None):
            return dict(value["ros__parameters"])
    raise SchemaError("找不到 ros__parameters 段（既不是 /** 也不是具名节点）")
