"""预研能力（PRESTUDY）：自由描述 / 多目标框选 / 步骤规划。

**这些能力不进入主线**。主线只交付"指出对象位置"，因为这三项在同一模型上输出质量参差。
本模块的存在理由是把它们**接口化并量化**，让"到底差在哪、差多少"有数据，而不是靠印象判死。

启用方式：配置里 ``prestudy.enabled=True``（或 ``PHYSBRAIN_PRESTUDY=1``）。
未启用时这些工具**不注册**——不在工具面上出现，agent 也就不会误用。

坐标与主线同源（``tools.parse_*`` / ``tools.to_pixels``），避免两套换算。
"""

from __future__ import annotations

import re
from typing import Any

from . import tools as base
from .images import DEFAULT_MAX_WIDTH, ImageError, annotate_boxes, load_image, resolve_image
from .ollama_client import BusyError, ModelServiceError

BOX_PROMPT = (
    "Return a bounding box for the {target} in the form [x1,y1,x2,y2], normalized to 0-1000. "
    "If the object is not present in the image, reply with exactly: not found"
)
PLAN_PROMPT = "Give a short step-by-step plan to {instruction}. Keep it under 8 steps."
DESCRIBE_PROMPT = "Describe the scene clearly and concretely. Mention objects and their positions."

MAX_BOX_TARGETS = 3
EXTRA_TOOL_NAMES = ["pb_describe", "pb_boxes", "pb_plan"]

_NUM = re.compile(r"(?<![A-Za-z_])-?\d+(?:\.\d+)?")


def parse_box(text: str) -> tuple[float, float, float, float, str] | None:
    """取第一个框，规范成 x1≤x2、y1≤y2。数字口径与 ``tools`` 一致（不吃标识符里的数字）。"""
    nums = [float(m) for m in _NUM.findall(text or "")]
    if len(nums) < 4:
        return None
    x1, y1, x2, y2 = nums[:4]
    space = base._space([x1, y1, x2, y2])
    if x1 > x2:
        x1, x2 = x2, x1
    if y1 > y2:
        y1, y2 = y2, y1
    return x1, y1, x2, y2, space


def _prepare(client, image_base64: str, image_path: str, max_width: int):
    cfg = client.cfg
    raw, _label = resolve_image(image_base64, image_path,
                                allow_dir=cfg.image_allow_dir, max_mb=cfg.limits.max_image_mb)
    img = load_image(raw)
    jpeg, (w, h) = _encode(img, max_width)
    return jpeg, img, (w, h)


def _encode(img, max_width: int):
    from .images import encode_for_model

    return encode_for_model(img, max_width)


# ---------------------------------------------------------------- 预研工具实现
def describe(client, *, image_base64: str = "", image_path: str = "",
             question: str = "", tier: str | None = None,
             max_width: int = DEFAULT_MAX_WIDTH, num_predict: int = 320) -> list[Any]:
    q = (question or "").strip() or DESCRIBE_PROMPT
    try:
        jpeg, _img, _size = _prepare(client, image_base64, image_path, max_width)
    except ImageError as exc:
        return base._fail(str(exc))
    except Exception as exc:
        return base._fail(base._describe_error(exc))
    try:
        res = client.generate(tier, q, image_jpeg=jpeg, num_predict=num_predict)
    except BusyError as exc:
        return base._fail(str(exc), retry_after_s=exc.retry_after_s)
    except Exception as exc:
        return base._fail(base._describe_error(exc))
    payload = {"ok": bool(res.text), "answer": res.text, "question": q, **base._meta(res)}
    if not res.text:
        payload["reason"] = "the model returned an empty answer; retry with a shorter question"
    return [base._text(payload)]


def boxes(client, *, targets: str, image_base64: str = "", image_path: str = "",
          tier: str | None = None, max_width: int = DEFAULT_MAX_WIDTH,
          num_predict: int = 64) -> list[Any]:
    names = [t.strip() for t in re.split(r"[,;，、]", targets or "") if t.strip()]
    if not names:
        return base._fail("targets is empty: give one or more objects separated by commas")
    if len(names) > MAX_BOX_TARGETS:
        return base._fail(
            f"too many targets ({len(names)}); at most {MAX_BOX_TARGETS} per call because each "
            "target costs one model call on a single GPU")
    try:
        jpeg, img, (w, h) = _prepare(client, image_base64, image_path, max_width)
    except ImageError as exc:
        return base._fail(str(exc))
    except Exception as exc:
        return base._fail(base._describe_error(exc))

    results, draw_items, failures = [], [], []
    meta: dict[str, Any] = {}
    for name in names:
        try:
            res = client.generate(tier, BOX_PROMPT.format(target=name),
                                  image_jpeg=jpeg, num_predict=num_predict)
        except BusyError as exc:
            return base._fail(str(exc), retry_after_s=exc.retry_after_s, partial=results)
        except Exception as exc:
            failures.append(f"{name}: {base._describe_error(exc)}")
            continue
        meta = base._meta(res)
        if base._NOT_FOUND.search(res.text or ""):
            failures.append(f"{name}: model reports not present")
            continue
        parsed = parse_box(res.text)
        if parsed is None:
            failures.append(f"{name}: no parseable box (raw={res.text!r})")
            continue
        x1, y1, x2, y2, space = parsed
        p1, p3 = base.to_pixels(x1, w, space), base.to_pixels(y1, h, space)
        p2, p4 = base.to_pixels(x2, w, space), base.to_pixels(y2, h, space)
        results.append({
            "label": name,
            "coordinate_space": space,
            "box_normalized": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
            "box_pixels": [round(p1, 1), round(p3, 1), round(p2, 1), round(p4, 1)],
            "raw": res.text,
        })
        draw_items.append({"label": name, "x1": p1, "y1": p3, "x2": p2, "y2": p4})

    payload: dict[str, Any] = {
        "ok": bool(results) and not failures,
        "boxes": results,
        "failures": failures,
        "image": {"width": w, "height": h},
        **meta,
    }
    if not results:
        payload["reason"] = "no box could be parsed for any target"
        return [base._text(payload)]
    return [base._text(payload), base._image_block(annotate_boxes(img, draw_items))]


def plan(client, *, instruction: str, image_base64: str = "", image_path: str = "",
         tier: str | None = None, max_width: int = DEFAULT_MAX_WIDTH,
         num_predict: int = 400) -> list[Any]:
    text = (instruction or "").strip()
    if not text:
        return base._fail("instruction is empty: state the goal")
    try:
        jpeg, _img, _size = _prepare(client, image_base64, image_path, max_width)
    except ImageError as exc:
        return base._fail(str(exc))
    except Exception as exc:
        return base._fail(base._describe_error(exc))
    try:
        res = client.generate(tier or "large", PLAN_PROMPT.format(instruction=text),
                              image_jpeg=jpeg, num_predict=num_predict)
    except BusyError as exc:
        return base._fail(str(exc), retry_after_s=exc.retry_after_s)
    except Exception as exc:
        return base._fail(base._describe_error(exc))
    steps = [
        re.sub(r"^\s*(?:\d+[.)]|[-*•])\s*", "", line).strip()
        for line in res.text.splitlines() if line.strip()
    ]
    payload = {"ok": bool(steps), "instruction": text, "steps": steps,
               "raw": res.text, **base._meta(res)}
    if not steps:
        payload["reason"] = "the model returned no plan"
    return [base._text(payload)]
