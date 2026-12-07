"""配置/相机解析的纯逻辑测试（无 ROS、无硬件）。"""

from __future__ import annotations

import json

import pytest

from lite_frame_service.config import (
    DEFAULT_CAMERA_TOPICS,
    CameraSpec,
    ConfigError,
    FrameServiceConfig,
    parse_config,
)


def test_defaults_cover_three_cameras() -> None:
    config = parse_config({})
    assert config.names() == ("head", "wrist_left", "wrist_right")
    assert config.cameras["head"].topic == DEFAULT_CAMERA_TOPICS["head"]
    assert config.resolve("left") == "wrist_left"
    assert config.resolve("RIGHT") == "wrist_right"


def test_defaults_are_documented() -> None:
    config = FrameServiceConfig()
    assert config.frame_service == "/lite_vision/frame/capture"
    assert config.describe_service == "/lite_vision/cameras"
    assert config.timeout_s == pytest.approx(2.0)
    assert config.fresh_age_s == pytest.approx(0.5)
    assert config.stale_after_s == pytest.approx(2.0)


def test_parse_config_from_json_string() -> None:
    params = {
        "cameras": json.dumps(
            {
                "head": {"topic": "/camera/color/image_raw/compressed"},
                "wrist_left": "/usb_cam/left/image_raw/compressed",
            }
        ),
        "timeout_s": 3.0,
        "fresh_age_s": 0.2,
    }
    config = parse_config(params)
    assert config.names() == ("head", "wrist_left")
    assert config.cameras["head"].topic == "/camera/color/image_raw/compressed"
    assert config.cameras["wrist_left"].topic == "/usb_cam/left/image_raw/compressed"   # 简写
    assert config.timeout_s == pytest.approx(3.0)
    assert config.fresh_age_s == pytest.approx(0.2)


def test_missing_topic_falls_back_to_default_for_known_name() -> None:
    config = parse_config({"cameras": {"head": {}}})
    assert config.cameras["head"].topic == DEFAULT_CAMERA_TOPICS["head"]


def test_unknown_camera_is_rejected_not_guessed() -> None:
    config = parse_config({"cameras": {"wrist_left": {"topic": "/a"}, "wrist_right": {"topic": "/b"}}})
    assert config.resolve("left") == "wrist_left"
    with pytest.raises(KeyError, match="configured"):
        config.resolve("head")          # 没配置 head 就报错，别猜
    with pytest.raises(KeyError):
        config.resolve("")


def test_empty_camera_name_or_topic_is_rejected() -> None:
    with pytest.raises(ConfigError, match="name"):
        CameraSpec(name="  ", topic="/a")
    with pytest.raises(ConfigError, match="topic"):
        CameraSpec(name="head", topic="")


def test_bad_json_reports_actionable_error() -> None:
    with pytest.raises(ConfigError, match="JSON"):
        parse_config({"cameras": "{not json"})
    with pytest.raises(ConfigError, match="映射"):
        parse_config({"cameras": [1, 2]})


def test_negative_timings_are_rejected() -> None:
    for label in ("timeout_s", "fresh_age_s", "stale_after_s"):
        with pytest.raises(ConfigError, match=label):
            parse_config({label: 0})
        with pytest.raises(ConfigError, match=label):
            parse_config({label: -1.0})
        with pytest.raises(ConfigError, match=label):
            parse_config({label: "abc"})


def test_blank_timing_uses_default() -> None:
    config = parse_config({"timeout_s": "", "fresh_age_s": None})
    assert config.timeout_s == pytest.approx(2.0)
    assert config.fresh_age_s == pytest.approx(0.5)
