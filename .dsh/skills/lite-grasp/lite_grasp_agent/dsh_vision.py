#!/usr/bin/env python3
"""可选：把"这是什么物体"外包给 dsh / 多模态 API，动作仍在板内闭环。

边界（很重要）
--------------
* **出去**：一张头相机 jpeg + 候选清单（序号/像素框/尺寸/高度/形状）。
* **回来**：每个候选的类别名（如 `cola_bottle` / `foam_block`）+ 置信度。
* 不外发：关节状态、运动目标、任何控制指令；板子也不需要入站端口。

调用方式（三选一，用环境变量切换）：

    # 1) OpenAI 兼容的 /v1/chat/completions（dsh 网关、vLLM、ollama 都是这个形状）
    export LITE_VISION_PROVIDER=openai
    export LITE_VISION_ENDPOINT=http://127.0.0.1:8000/v1/chat/completions
    export LITE_VISION_MODEL=Qwen2.5-VL-7B-Instruct
    export LITE_VISION_API_KEY=sk-xxx

    # 2) 自定义 HTTP：POST {"image_b64":..., "prompt":..., "candidates":[...]}
    export LITE_VISION_PROVIDER=http
    export LITE_VISION_ENDPOINT=http://127.0.0.1:8080/classify

    # 3) 关闭（默认）：只用几何/颜色/形状
    export LITE_VISION_PROVIDER=none

设计约束
--------
* 只允许在**感知阶段**调用（发目标之前），超时默认 8 s，失败/超时一律返回
  `{"ok": false, "reason": ...}`，调用方继续走几何路径——绝不阻塞运控。
* 返回值必须映射回我们的候选序号；对不上号的标签直接丢弃。
"""
from __future__ import annotations

import base64
import json
import os
import re
import time
import urllib.error
import urllib.request

DEFAULT_TIMEOUT = 8.0
_MAX_IMAGE = 900          # 长边缩到这个像素数再上传（够看清物体，省带宽）


def config():
    return {
        "provider": os.environ.get("LITE_VISION_PROVIDER", "none").strip().lower(),
        "endpoint": os.environ.get("LITE_VISION_ENDPOINT", "").strip(),
        "model": os.environ.get("LITE_VISION_MODEL", "Qwen2.5-VL-7B-Instruct").strip(),
        "api_key": os.environ.get("LITE_VISION_API_KEY", "").strip(),
        "timeout": float(os.environ.get("LITE_VISION_TIMEOUT", DEFAULT_TIMEOUT)),
    }


def available():
    c = config()
    return c["provider"] in ("openai", "http") and bool(c["endpoint"])


def _encode_jpeg(image_bgr, max_side=_MAX_IMAGE):
    import cv2
    h, w = image_bgr.shape[:2]
    s = max_side / max(h, w)
    if s < 1.0:
        image_bgr = cv2.resize(image_bgr, (int(w * s), int(h * s)))
    ok, buf = cv2.imencode(".jpg", image_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
    if not ok:
        raise RuntimeError("jpeg encode failed")
    return base64.b64encode(buf.tobytes()).decode()


def build_prompt(candidates):
    lines = [
        "你是机械臂视觉助手。图里是俯视桌面，目标物体已经用红框标出并编号。",
        "请判断每个编号框里是什么物体，只输出 JSON，不要解释：",
        '{"objects":[{"index":0,"label":"cola_bottle","confidence":0.0}]}',
        "label 用小写下划线英文，例如 cola_bottle / water_bottle / foam_block /"
        " cardboard_box / paper_cup / sponge / block / unknown。",
        "",
        "候选：",
    ]
    for i, c in enumerate(candidates):
        b = c.get("bbox_px") or [0, 0, 0, 0]
        lines.append(
            f"#{i}: 像素框 x={b[0]} y={b[1]} w={b[2]} h={b[3]}; "
            f"高度={c.get('height_m', 0)*1000:.0f}mm; "
            f"短边={c.get('extent_short_m', 0)*1000:.0f}mm; "
            f"长边={c.get('extent_long_m', 0)*1000:.0f}mm; "
            f"形状={c.get('shape', '?')}")
    return "\n".join(lines)


def draw_boxes(image, candidates):
    """把候选框画到图上再上传，帮助模型把"编号"和物体对上。"""
    import cv2
    img = image.copy()
    for i, c in enumerate(candidates):
        b = c.get("bbox_px")
        if not b:
            continue
        x0, y0, w, h = [int(v) for v in b]
        cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (0, 0, 255), 2)
        cv2.putText(img, str(i), (x0 + 2, max(14, y0 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    return img


def _post_json(url, payload, api_key=None, timeout=8.0):
    data = json.dumps(payload).encode()
    req = urllib.request.Request(url, data=data,
                                 headers={"Content-Type": "application/json"})
    if api_key:
        req.add_header("Authorization", f"Bearer {api_key}")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode())


def _extract_json(text):
    """从模型输出里抠出第一个完整 JSON 对象（容忍 ```json 包裹和前后废话）。"""
    if isinstance(text, (dict, list)):
        return text
    if not text:
        raise ValueError("empty response")
    fenced = re.search(r"```(?:json)?\s*(.+?)```", text, re.S)
    if fenced:
        text = fenced.group(1)
    start = None
    depth = 0
    for i, ch in enumerate(text):
        if ch == "{":
            if depth == 0:
                start = i
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0 and start is not None:
                return json.loads(text[start:i + 1])
    raise ValueError("no json object in response")


def _parse_labels(payload, n_candidates):
    """把各种可能的返回结构统一成 [{index,label,confidence}]。"""
    if isinstance(payload, dict) and "objects" in payload:
        items = payload["objects"]
    elif isinstance(payload, dict) and "labels" in payload:
        items = payload["labels"]
    elif isinstance(payload, list):
        items = payload
    else:
        raise ValueError(f"unexpected response structure: {type(payload)}")
    out = []
    for it in items:
        if not isinstance(it, dict):
            continue
        try:
            idx = int(it.get("index", -1))
        except (TypeError, ValueError):
            idx = -1
        label = str(it.get("label") or it.get("class") or "").strip().lower()
        label = re.sub(r"[\s\-]+", "_", label)
        conf = it.get("confidence", it.get("score", 0.0))
        try:
            conf = float(conf)
        except (TypeError, ValueError):
            conf = 0.0
        if 0 <= idx < n_candidates and label:
            out.append({"index": idx, "label": label, "confidence": round(conf, 3)})
    return out


def classify(image_bgr, candidates, timeout=None, prompt_extra=None):
    """给候选打语义标签。失败一律软返回（ok=False），调用方回退到几何判断。"""
    c = config()
    n = len(candidates)
    if n == 0:
        return {"ok": False, "reason": "no candidates"}
    if c["provider"] == "none" or not c["endpoint"]:
        return {"ok": False, "reason": "vision api disabled (LITE_VISION_PROVIDER=none)"}
    t0 = time.monotonic()
    try:
        img = draw_boxes(image_bgr, candidates)
        b64 = _encode_jpeg(img)
        prompt = build_prompt(candidates)
        if prompt_extra:
            prompt += "\n" + str(prompt_extra)
        if c["provider"] == "openai":
            payload = {
                "model": c["model"],
                "temperature": 0,
                "max_tokens": 400,
                "messages": [{
                    "role": "user",
                    "content": [
                        {"type": "text", "text": prompt},
                        {"type": "image_url",
                         "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                }],
            }
        else:
            payload = {"image_b64": b64, "prompt": prompt, "candidates": candidates}

        raw = _post_json(c["endpoint"], payload, c["api_key"] or None,
                         timeout or c["timeout"])
        if c["provider"] == "openai":
            try:
                text = raw["choices"][0]["message"]["content"]
            except (KeyError, IndexError, TypeError) as exc:
                raise ValueError(f"bad openai response: {exc}") from exc
        else:
            text = raw
        labels = _parse_labels(_extract_json(text) if not isinstance(text, (dict, list)) else text, n)
        if not labels:
            return {"ok": False, "reason": "no usable labels", "latency_ms": int((time.monotonic() - t0) * 1000)}
        return {"ok": True, "labels": labels, "provider": c["provider"],
                "model": c["model"], "latency_ms": int((time.monotonic() - t0) * 1000)}
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        return {"ok": False, "reason": f"network: {exc}",
                "latency_ms": int((time.monotonic() - t0) * 1000)}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "reason": f"{type(exc).__name__}: {exc}",
                "latency_ms": int((time.monotonic() - t0) * 1000)}


def label_candidates(image_bgr, candidates, timeout=None):
    """就地给 candidates 补 `class_label` / `class_source` / `class_confidence`。

    返回一份可直接放进报告的分类摘要；API 不可用时不做任何改动。
    """
    res = classify(image_bgr, candidates, timeout=timeout)
    if res.get("ok"):
        for it in res["labels"]:
            cand = candidates[it["index"]]
            cand["class_label"] = it["label"]
            cand["class_source"] = "vision_api"
            cand["class_confidence"] = it["confidence"]
        res["labeled"] = len(res["labels"])
    else:
        for cand in candidates:
            cand.setdefault("class_label", None)
            cand.setdefault("class_source", "geometry")
            cand.setdefault("class_confidence", 0.0)
    return res
