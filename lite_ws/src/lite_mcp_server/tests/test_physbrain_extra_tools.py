"""预研能力的单元测试：只测逻辑，不联网。

这些能力不进入主线，所以测试重点不是"答得好不好"，而是**接口行为是否可预期**：
部分成功怎么表达、缺席怎么表达、解析失败怎么表达。
"""

from __future__ import annotations

import base64
import io
import json

import pytest

from physbrain_mcp import tools, tools_extra
from physbrain_mcp.config import Config, Limits, ModelTier, OllamaConfig, ServerConfig
from physbrain_mcp.ollama_client import GenResult


class FakeClient:
    def __init__(self, texts: list[str] | str = "[(320, 670)]") -> None:
        self.cfg = Config(
            server=ServerConfig(),
            ollama=OllamaConfig(base_url="http://model.invalid:11434"),
            limits=Limits(max_concurrent=1, queue_wait_s=0.1, max_image_mb=1.0),
            tiers={"small": ModelTier("small", "m:small", 8192, 10.0)},
            default_tier="small",
            image_allow_dir="/tmp",
        )
        self.texts = texts if isinstance(texts, list) else [texts]
        self.n = 0

    def generate(self, tier, prompt, **kw):
        text = self.texts[min(self.n, len(self.texts) - 1)]
        self.n += 1
        return GenResult(text=text, model="m:small", tier=tier or "small", latency_s=0.2,
                         queue_wait_s=0.0, model_switch=False,
                         eval_count=5, prompt_eval_count=900)


def _png_b64() -> str:
    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", (8, 8), (9, 9, 9)).save(buf, format="PNG")
    return base64.b64encode(buf.getvalue()).decode()


# ------------------------------------------------------------------ parse_box
def test_parse_box_normalises_and_swaps():
    got = tools_extra.parse_box("[400, 700, 200, 100]")
    assert got is not None
    x1, y1, x2, y2, space = got
    assert (x1, y1, x2, y2) == (200.0, 100.0, 400.0, 700.0)
    assert space == "normalized_0_1000"


def test_parse_box_ignores_identifier_digits():
    """``bbox_2d`` 里的 2 不能当坐标（与主线同一个坑）。"""
    got = tools_extra.parse_box('[{"bbox_2d":[100,200,300,400]}]')
    assert got is not None and got[:4] == (100.0, 200.0, 300.0, 400.0)


def test_parse_box_returns_none_without_four_numbers():
    assert tools_extra.parse_box("no box here") is None


# ------------------------------------------------------------------ describe
def test_describe_returns_answer():
    out = tools_extra.describe(FakeClient("three red squares"), image_base64=_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is True and "three red squares" in payload["answer"]


def test_describe_empty_answer_is_failure():
    out = tools_extra.describe(FakeClient(""), image_base64=_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False and "empty answer" in payload["reason"]


# ------------------------------------------------------------------ boxes
def test_boxes_reports_not_found_as_failure():
    out = tools_extra.boxes(FakeClient("not found"), targets="the elephant",
                            image_base64=_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False
    assert any("not present" in f for f in payload["failures"])


def test_boxes_partial_success_carries_both_sides():
    out = tools_extra.boxes(FakeClient(["[10,20,30,40]", "no box"]),
                            targets="cup, laptop", image_base64=_png_b64())
    payload = json.loads(out[0])
    assert payload["ok"] is False
    assert len(payload["boxes"]) == 1 and payload["failures"]


def test_boxes_caps_targets():
    out = tools_extra.boxes(FakeClient(), targets="a, b, c, d", image_base64=_png_b64())
    assert "too many targets" in json.loads(out[0])["reason"]


# ------------------------------------------------------------------ plan
def test_plan_splits_numbered_steps():
    text = "1. Pick up the block.\n2. Move left.\n3. Release."
    out = tools_extra.plan(FakeClient(text), instruction="move the block",
                           image_base64=_png_b64())
    payload = json.loads(out[0])
    assert payload["steps"] == ["Pick up the block.", "Move left.", "Release."]
    assert payload["ok"] is True


def test_plan_defaults_to_the_large_tier():
    client = FakeClient("1. a\n2. b")
    tools_extra.plan(client, instruction="do something", image_base64=_png_b64())
    assert client.n == 1


def test_plan_requires_instruction():
    out = tools_extra.plan(FakeClient(), instruction="  ", image_base64=_png_b64())
    assert json.loads(out[0])["ok"] is False


# ------------------------------------------------- 主线与预研的边界不能互相污染
def test_prestudy_tools_are_not_in_the_mainline_surface():
    assert tools.TOOL_NAMES == ["pb_capabilities", "pb_locate"]
    assert set(tools_extra.EXTRA_TOOL_NAMES).isdisjoint(tools.TOOL_NAMES)


def test_mainline_tools_module_does_not_export_weak_capabilities():
    for absent in ("describe", "boxes", "plan"):
        assert not hasattr(tools, absent), f"tools.{absent} 不该存在（那是预研）"
