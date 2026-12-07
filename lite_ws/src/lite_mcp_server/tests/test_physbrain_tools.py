"""纯逻辑测试：坐标解析、图像沙箱、以及**只有一个正式能力**这件事本身。

工具面的克制体现在测试里：这里断言"没有框选/规划/描述工具"，
避免以后有人顺手把不稳定能力加回来而不自知。
"""

from __future__ import annotations

import base64
import io
import json

import pytest

from physbrain_mcp import tools
from physbrain_mcp.config import Config, Limits, ModelTier, OllamaConfig, ServerConfig
from physbrain_mcp.images import ImageError, resolve_image
from physbrain_mcp.ollama_client import BusyError, GenResult, ModelServiceError


class FakeClient:
    """最小替身：返回预设文本，或按需抛指定异常。"""

    def __init__(self, text: str = "[(320, 670)]", exc: Exception | None = None) -> None:
        self.cfg = Config(
            server=ServerConfig(),
            ollama=OllamaConfig(base_url="http://model.invalid:11434"),
            limits=Limits(max_concurrent=1, queue_wait_s=0.1, max_image_mb=1.0),
            tiers={"small": ModelTier("small", "m:small", 8192, 10.0)},
            default_tier="small",
            image_allow_dir="/tmp",
        )
        self.text = text
        self.exc = exc
        self.calls: list[dict] = []

    def generate(self, tier, prompt, **kw):
        self.calls.append({"tier": tier, "prompt": prompt, **kw})
        if self.exc:
            raise self.exc
        return GenResult(text=self.text, model="m:small", tier="small",
                         latency_s=0.5, queue_wait_s=0.0, model_switch=False,
                         eval_count=7, prompt_eval_count=1000)

    def health(self):
        return {"ok": True, "version": "0.40.18", "installed": ["m:small"]}


def _tiny_png_b64() -> str:
    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", (8, 8), (10, 20, 30)).save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()


# ------------------------------------------------------------------ 坐标解析
@pytest.mark.parametrize("text,expected", [
    ("[(320, 670)]", (320.0, 670.0)),
    ("{(600, 580)}", (600.0, 580.0)),
    ("(620, 590)", (620.0, 590.0)),
    ("the point is at 210, 300 exactly", (210.0, 300.0)),
])
def test_parse_point_variants(text, expected):
    got = tools.parse_point(text)
    assert got is not None
    assert (got[0], got[1]) == expected


def test_parse_point_rejects_text_without_two_numbers():
    assert tools.parse_point("no coordinates here") is None


def test_space_detects_pixel_coordinates():
    assert tools._space([1200, 300]) == "pixels"
    assert tools._space([999, 1]) == "normalized_0_1000"


def test_to_pixels_maps_normalised_and_clamps():
    assert tools.to_pixels(500, 640, "normalized_0_1000") == 320.0
    assert tools.to_pixels(5000, 640, "pixels") == 640.0
    assert tools.to_pixels(-5, 480, "pixels") == 0.0


# ------------------------------------------------------------------ 图像沙箱
def test_resolve_image_accepts_base64_and_data_uri():
    b64 = _tiny_png_b64()
    data, label = resolve_image(image_base64=b64, allow_dir="/tmp")
    assert data and label == "base64"
    data2, _ = resolve_image(image_base64="data:image/png;base64," + b64, allow_dir="/tmp")
    assert data2 == data


def test_resolve_image_requires_exactly_one_form():
    with pytest.raises(ImageError):
        resolve_image(image_base64="", image_path="", allow_dir="/tmp")
    with pytest.raises(ImageError):
        resolve_image(image_base64=_tiny_png_b64(), image_path="/tmp/x.jpg", allow_dir="/tmp")


def test_resolve_image_refuses_path_outside_sandbox(tmp_path):
    outside = tmp_path / "secret.png"
    outside.write_bytes(b"\x89PNG\r\n\x1a\n")
    with pytest.raises(ImageError) as exc:
        resolve_image(image_path=str(outside), allow_dir="/tmp/physbrain-sandbox-not-exist")
    assert "outside image_allow_dir" in str(exc.value)


def test_resolve_image_refuses_oversized(tmp_path):
    f = tmp_path / "big.png"
    f.write_bytes(b"\x89PNG" + b"0" * 2048)
    with pytest.raises(ImageError) as exc:
        resolve_image(image_path=str(f), allow_dir=tmp_path, max_mb=0.0005)
    assert "over the" in str(exc.value)


# ------------------------------------------------------------------ 核心能力
def test_locate_returns_text_and_image_blocks():
    out = tools.locate(FakeClient("[(500, 500)]"), target="the cup",
                       image_base64=_tiny_png_b64())
    assert len(out) == 2, "locate 必须回 [文本, 标注图]"
    payload = json.loads(out[0])
    assert payload["ok"] is True
    assert payload["point_pixels"]["x"] == 4.0     # 8px 宽图，归一化 500 → 4px
    assert payload["coordinate_space"] == "normalized_0_1000"
    assert payload["image"] == {"width": 8, "height": 8}


def test_locate_uses_the_configured_default_model_only():
    client = FakeClient()
    tools.locate(client, target="the cup", image_base64=_tiny_png_b64())
    assert client.calls[0]["tier"] is None, "工具面不暴露档位，档位由配置决定"


def test_locate_prompt_asks_for_a_single_point():
    client = FakeClient()
    tools.locate(client, target="the red headphones", image_base64=_tiny_png_b64())
    prompt = client.calls[0]["prompt"]
    assert "the red headphones" in prompt and "(x, y)" in prompt


def test_locate_reports_unparseable_answer_without_raising():
    out = tools.locate(FakeClient("I could not find it"), target="the cup",
                       image_base64=_tiny_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False
    assert "no parseable coordinate" in payload["reason"]
    assert payload["raw"] == "I could not find it"


def test_locate_requires_target():
    out = tools.locate(FakeClient(), target="  ", image_base64=_tiny_png_b64())
    assert json.loads(out[0])["ok"] is False


def test_busy_becomes_retryable_failure():
    out = tools.locate(FakeClient(exc=BusyError("server busy", retry_after_s=5)),
                       target="the cup", image_base64=_tiny_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False
    assert payload["retry_after_s"] == 5


def test_service_error_becomes_actionable_failure():
    out = tools.locate(FakeClient(exc=ModelServiceError("cannot reach the model service")),
                       target="the cup", image_base64=_tiny_png_b64())
    assert "cannot reach" in json.loads(out[0])["reason"]


# --------------------------------------------------------------- 能力面的克制
def test_only_two_tools_are_exposed():
    assert tools.TOOL_NAMES == ["pb_capabilities", "pb_locate"]


@pytest.mark.parametrize("absent", ["describe", "boxes", "plan"])
def test_weak_capabilities_are_not_implemented(absent):
    """描述/多目标/规划曾经存在过，但输出质量不稳，已从工具面撤下。"""
    assert not hasattr(tools, absent), f"tools.{absent} 不该存在：能力面要克制"


def test_capabilities_declares_scope_and_what_is_not_offered():
    payload = json.loads(tools.capabilities(FakeClient())[0])
    assert payload["ok"] is True
    assert payload["capability"]["tool"] == "pb_locate"
    assert payload["limits"]["targets_per_call"] == 1
    assert set(payload["not_offered"]) == {
        "scene_description", "multi_object", "step_planning", "action_chunks"
    }
    assert payload["tools"] == tools.TOOL_NAMES

# ------------------------------------------------------- 解析器的两处防误用
def test_identifier_digits_are_not_read_as_coordinates():
    """``bbox_2d`` 里的 2 曾经被当成 x —— 必须只认真正的坐标数字。"""
    got = tools.parse_answer('[{"bbox_2d":[458,204,602,426]}]')
    assert got.kind == "point"
    assert got.derived_from == "bbox_center"
    assert (got.x, got.y) == ((458 + 602) / 2, (204 + 426) / 2)


def test_box_answer_becomes_its_centre_with_provenance():
    out = tools.locate(FakeClient('[{"bbox_2d":[458,204,602,426]}]'), target="the mug",
                       image_base64=_tiny_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is True
    assert payload["derived_from"] == "bbox_center"
    assert payload["point_normalized"] == {"x": 530.0, "y": 315.0}


@pytest.mark.parametrize("text", [
    "not found", "Not Found.", "I cannot find it", "no such object in the image",
])
def test_absent_object_is_reported_as_absence(text):
    out = tools.locate(FakeClient(text), target="the elephant",
                       image_base64=_tiny_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False
    assert "not present in this image" in payload["reason"]
    assert payload["raw"] == text


def test_prompt_asks_the_model_to_say_when_absent():
    client = FakeClient()
    tools.locate(client, target="the mug", image_base64=_tiny_png_b64())
    assert "not found" in client.calls[0]["prompt"].lower()


def test_parse_point_still_works_for_the_simple_case():
    assert tools.parse_point("[(320, 675)]") == (320.0, 675.0, "normalized_0_1000")
