"""配置解析（无 ROS 依赖，便于单测）。

服务是**纯消费者**：不打开任何设备，只订阅 ``lite_vision_ros2``（usb_cam / RealSense）
已经发布的压缩话题，缓存最新一帧。这样与 VLA 的 30 Hz 采集天然共存——谁都不抢设备。

```yaml
cameras:
  head:        {topic: /deepcybo/lite/camera/head/image_raw/compressed}
  wrist_left:  {topic: /deepcybo/lite/camera/wrist_left/image_raw/compressed}
  wrist_right: {topic: /deepcybo/lite/camera/wrist_right/image_raw/compressed}
frame_service: /lite_vision/frame/capture
describe_service: /lite_vision/cameras
timeout_s: 2.0        # 等一帧新画面的上限
fresh_age_s: 0.5      # 缓存帧"够新"的阈值；够新就直接返回，不等下一帧
stale_after_s: 2.0    # 超过这个年龄算"这路不可用"（DescribeCameras 用）
```

帧率不在这里配：它属于**采集侧**（`usb_cam` 的 `framerate`）。按用途各一份 params：
`params_vla.yaml`（数采 30 Hz）/ `params_agent.yaml`（Agent 读图 10 Hz）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping

DEFAULT_CAMERA_TOPICS: Mapping[str, str] = {
    "head": "/deepcybo/lite/camera/head/image_raw/compressed",
    "wrist_left": "/deepcybo/lite/camera/wrist_left/image_raw/compressed",
    "wrist_right": "/deepcybo/lite/camera/wrist_right/image_raw/compressed",
}
CAMERA_ALIASES: Mapping[str, str] = {
    "head": "head",
    "wrist_left": "wrist_left",
    "left": "wrist_left",
    "wrist_right": "wrist_right",
    "right": "wrist_right",
}


class ConfigError(ValueError):
    """配置不合法；message 面向现场。"""


@dataclass(frozen=True)
class CameraSpec:
    name: str
    topic: str

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ConfigError("相机 name 不能为空")
        if not self.topic.strip():
            raise ConfigError(f"{self.name}: topic 不能为空")


@dataclass(frozen=True)
class FrameServiceConfig:
    cameras: Mapping[str, CameraSpec] = field(default_factory=dict)
    frame_service: str = "/lite_vision/frame/capture"
    describe_service: str = "/lite_vision/cameras"
    timeout_s: float = 2.0
    fresh_age_s: float = 0.5
    stale_after_s: float = 2.0
    save_dir: str = "~/.cache/lite_vision/frame"

    def names(self) -> tuple[str, ...]:
        return tuple(self.cameras)

    def resolve(self, name: str) -> str:
        key = str(name or "").strip().lower()
        canonical = CAMERA_ALIASES.get(key)
        if canonical is None or canonical not in self.cameras:
            raise KeyError(
                f"unknown camera {name!r}; configured: {sorted(self.cameras)} "
                "(aliases: left -> wrist_left, right -> wrist_right)"
            )
        return canonical


def parse_config(params: Mapping[str, Any]) -> FrameServiceConfig:
    """ROS 参数 → 配置（``cameras`` 接受 JSON 字符串或 dict）。"""
    raw = params.get("cameras")
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        raw = {name: {"topic": topic} for name, topic in DEFAULT_CAMERA_TOPICS.items()}
    elif isinstance(raw, str):
        import json

        try:
            raw = json.loads(raw)
        except ValueError as exc:
            raise ConfigError(f"cameras 参数不是合法 JSON：{exc}") from exc
    if not isinstance(raw, Mapping):
        raise ConfigError(f"cameras 必须是映射，收到 {type(raw).__name__}")

    cameras: dict[str, CameraSpec] = {}
    for name, spec in raw.items():
        if isinstance(spec, str):                    # 允许简写：直接给 topic
            spec = {"topic": spec}
        if not isinstance(spec, Mapping):
            raise ConfigError(f"{name}: 相机配置必须是映射或 topic 字符串")
        cameras[str(name)] = CameraSpec(
            name=str(name),
            topic=str(spec.get("topic", "") or DEFAULT_CAMERA_TOPICS.get(str(name), "")),
        )

    return FrameServiceConfig(
        cameras=cameras,
        frame_service=str(params.get("frame_service") or "/lite_vision/frame/capture"),
        describe_service=str(params.get("describe_service") or "/lite_vision/cameras"),
        timeout_s=_positive(params.get("timeout_s"), 2.0, "timeout_s"),
        fresh_age_s=_positive(params.get("fresh_age_s"), 0.5, "fresh_age_s"),
        stale_after_s=_positive(params.get("stale_after_s"), 2.0, "stale_after_s"),
        save_dir=str(params.get("save_dir") or "~/.cache/lite_vision/frame"),
    )


def _positive(value: Any, default: float, label: str) -> float:
    if value is None or value == "":
        return default
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{label} 必须是数字，收到 {value!r}") from exc
    if number <= 0:
        raise ConfigError(f"{label} 必须为正，收到 {number}")
    return number
