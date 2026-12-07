"""框架无关的工具实现：本服务**只有一个正式能力**——指出特定对象在图像中的位置。

为什么收得这么窄：模型在小尺寸对象定位上稳定可靠，而在自由描述、多目标框选、
步骤规划上输出质量参差。把不稳定能力摆到工具面上，等于把"看起来能用、实际常错"的东西
交给参赛者，现场会变成猜谜。

**两处刻意的防误用设计**（都是实测踩出来的，见 ``tests/test_tools.py``）：

* 提示词要求模型在目标不存在时明确回 ``not found``。实测 ``the elephant`` 这种画里没有的
  对象，模型会照常给一个自信的坐标——那是最危险的输出。明确拒绝比幻觉好。
* 解析器**不把标识符里的数字当坐标**（``bbox_2d`` 里的 ``2`` 曾经被误读成 x），
  并且在模型退化成返回框时取框中点、并把 ``derived_from`` 标出来。

约定（与 lite_mcp_server 一致）：**从不抛异常**，失败一律
``{"ok": false, "reason": "为什么 + 下一步"}``，且一定带回 ``raw``。
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from typing import Any

from .images import (
    DEFAULT_MAX_WIDTH,
    ImageError,
    annotate_point,
    encode_for_model,
    load_image,
    resolve_image,
)
from .ollama_client import BusyError, ModelClient, ModelServiceError

# 关键：要求模型对"不存在"明确表态。少了这句，模型会给一个自信的错坐标。
LOCATE_PROMPT = (
    "Locate the {target}. Reply with ONLY one point coordinate in the form (x, y). "
    "If the object is not present in the image, reply with exactly: not found"
)
_NOT_FOUND = re.compile(r"not\s*found|no\s+such|cannot\s+find|can't\s+find", re.IGNORECASE)
# 负向回顾：前面紧跟字母或下划线的数字不算坐标（否则 ``bbox_2d`` 的 2 会被吃掉）
_NUM = re.compile(r"(?<![A-Za-z_])-?\d+(?:\.\d+)?")
_BOX_HINT = re.compile(r"bbox|box|region", re.IGNORECASE)

TOOL_NAMES = ["pb_capabilities", "pb_locate"]


# --------------------------------------------------------------------- 解析
@dataclass(frozen=True)
class Parsed:
    """模型回答的解析结果：``point`` / ``not_found`` / ``unparsed``。"""

    kind: str
    x: float = 0.0
    y: float = 0.0
    space: str = ""
    derived_from: str = "point"


def _numbers(text: str) -> list[float]:
    return [float(m) for m in _NUM.findall(text or "")]


def _space(values: list[float]) -> str:
    """全部分量 ≤ 1000 → 归一化；否则像素。"""
    return "normalized_0_1000" if max(values) <= 1000.0 else "pixels"


def to_pixels(value: float, extent: int, space: str) -> float:
    """单轴坐标换算成像素（归一化按 0-1000 折算），结果 clamp 到图像内。"""
    px = value / 1000.0 * extent if space == "normalized_0_1000" else value
    return max(0.0, min(float(extent), px))


def parse_answer(text: str) -> Parsed:
    """把模型回答解析成点 / 不存在 / 解析失败。

    顺序有讲究：先判"不存在"（模型可能只回 ``not found``），再看数字。
    四个数字且带 box 字样时取框中点——模型偶尔退化成返回框，取中点比丢掉更有用，
    但要用 ``derived_from`` 告诉调用方这不是原始点。
    """
    if _NOT_FOUND.search(text or ""):
        return Parsed(kind="not_found")
    nums = _numbers(text)
    if len(nums) < 2:
        return Parsed(kind="unparsed")
    if len(nums) >= 4 and _BOX_HINT.search(text or ""):
        x1, y1, x2, y2 = nums[:4]
        space = _space([x1, y1, x2, y2])
        return Parsed(kind="point", x=(x1 + x2) / 2.0, y=(y1 + y2) / 2.0,
                      space=space, derived_from="bbox_center")
    x, y = nums[0], nums[1]
    return Parsed(kind="point", x=x, y=y, space=_space([x, y]))


def parse_point(text: str) -> tuple[float, float, str] | None:
    """兼容旧签名的薄封装：只关心点，其它情况返回 None。"""
    got = parse_answer(text)
    if got.kind != "point":
        return None
    return got.x, got.y, got.space


# --------------------------------------------------------------------- 杂项
def _text(payload: dict[str, Any]) -> str:
    return json.dumps(payload, ensure_ascii=False, default=str)


def _fail(reason: str, **extra: Any) -> list[Any]:
    payload: dict[str, Any] = {"ok": False, "reason": reason}
    payload.update(extra)
    return [_text(payload)]


def _meta(result: Any) -> dict[str, Any]:
    return {
        "model": result.model,
        "latency_s": round(result.latency_s, 2),
        "queue_wait_s": round(result.queue_wait_s, 2),
        "prompt_tokens": result.prompt_eval_count,
        "output_tokens": result.eval_count,
    }


def _describe_error(exc: Exception) -> str:
    if isinstance(exc, ImageError):
        return str(exc)
    if isinstance(exc, ModelServiceError):
        return str(exc)
    return f"{type(exc).__name__}: {exc}"


# ----------------------------------------------------------------------- tools
def capabilities(client: ModelClient) -> list[Any]:
    """Report the single capability this service provides, plus scope and limits."""
    cfg = client.cfg
    health = client.health()
    spec = cfg.tier_or_default(None)
    payload = {
        "ok": True,
        "service": "physbrain_mcp",
        "capability": {
            "name": "locate_object",
            "summary": "given one named object and an image, return where it is",
            "tool": "pb_locate",
            "outputs": ["normalised 0-1000 coordinate", "pixel coordinate", "annotated image"],
            "absence_report": "best-effort: the model often says 'not found' for an absent "
                              "object, but it can also return a confident point - always check "
                              "the annotated image before acting",
        },
        "model": {
            "name": spec.name,
            "num_ctx": spec.num_ctx,
            "reachable": health.get("ok", False),
            "version": health.get("version"),
            "installed": health.get("installed", []),
            "error": health.get("error"),
            "base_url": cfg.ollama.base_url,
        },
        "limits": {
            "max_concurrent": cfg.limits.max_concurrent,
            "queue_wait_s": cfg.limits.queue_wait_s,
            "max_image_mb": cfg.limits.max_image_mb,
            "targets_per_call": 1,
        },
        "image_input": {
            "forms": ["image_base64 (raw or data: URI)", "image_path (inside image_allow_dir)"],
            "image_allow_dir": cfg.image_allow_dir,
            "note": "camera frames saved by lite_mcp_server's get_camera_image(save_path=...) "
                    "can be passed here as image_path",
        },
        "not_offered": {
            "scene_description": "free-form description or visual Q&A is not part of this service",
            "multi_object": "one object per call; batch several calls instead",
            "step_planning": "plans are produced by your agent or the task side, not here",
            "action_chunks": "no end-effector trajectories are produced by this service",
        },
        "tools": TOOL_NAMES,
    }
    return [_text(payload)]


def locate(
    client: ModelClient,
    *,
    target: str,
    image_base64: str = "",
    image_path: str = "",
    max_width: int = DEFAULT_MAX_WIDTH,
) -> list[Any]:
    """Point at one named object; return its coordinate and an annotated image."""
    name = (target or "").strip()
    if not name:
        return _fail(
            "target is empty: name one concrete object, e.g. target='the red headphones'"
        )

    cfg = client.cfg
    try:
        raw, _label = resolve_image(
            image_base64, image_path,
            allow_dir=cfg.image_allow_dir, max_mb=cfg.limits.max_image_mb,
        )
        img = load_image(raw)
        jpeg, (w, h) = encode_for_model(img, max_width)
    except ImageError as exc:
        return _fail(str(exc))
    except Exception as exc:
        return _fail(_describe_error(exc))

    try:
        res = client.generate(None, LOCATE_PROMPT.format(target=name),
                              image_jpeg=jpeg, num_predict=48)
    except BusyError as exc:
        return _fail(str(exc), retry_after_s=exc.retry_after_s)
    except Exception as exc:
        return _fail(_describe_error(exc))

    got = parse_answer(res.text)
    if got.kind == "not_found":
        return _fail(
            f"the model reports {name!r} is not present in this image; "
            "check the object name, or send a frame where it is actually visible",
            target=name, raw=res.text, **_meta(res),
        )
    if got.kind == "unparsed":
        return _fail(
            "the model returned no parseable coordinate; retry with a more concrete object name "
            "(colour, material, position) or crop tighter around the object",
            raw=res.text, target=name, **_meta(res),
        )

    px, py = to_pixels(got.x, w, got.space), to_pixels(got.y, h, got.space)
    payload = {
        "ok": True,
        "target": name,
        "coordinate_space": got.space,
        "point_normalized": {"x": round(got.x, 1), "y": round(got.y, 1)},
        "point_pixels": {"x": round(px, 1), "y": round(py, 1)},
        "derived_from": got.derived_from,
        "image": {"width": w, "height": h},
        "raw": res.text,
        **_meta(res),
    }
    return [_text(payload), _image_block(annotate_point(img, px, py, f"{name} ({px:.0f},{py:.0f})"))]


def _image_block(data: bytes) -> Any:
    from .mcp_compat import image_content

    return image_content(data, "jpeg")
