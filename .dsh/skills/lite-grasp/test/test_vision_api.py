#!/usr/bin/env python3
"""dsh_vision（语义外包）单测：不需要相机/网络，全部走 monkeypatch。

覆盖：
  1. provider=none → 软失败，标注为 geometry，不抛异常
  2. OpenAI 形状响应（含 ```json 包裹）→ 正确解析并映射到候选序号
  3. 非法 index / 缺 label → 丢弃，不污染候选
  4. 网络异常 → 软失败
  5. pick_candidate 能按语义标签 / 口语名筛
"""
import base64
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from lite_grasp_agent import dsh_vision as V
from lite_grasp_agent import targets as T


def fake_image():
    return np.zeros((120, 160, 3), np.uint8)


CANDS = [
    {"bbox_px": [10, 10, 40, 60], "height_m": 0.20, "extent_short_m": 0.065,
     "extent_long_m": 0.065, "shape": "tall_cylinder"},
    {"bbox_px": [80, 40, 50, 30], "height_m": 0.04, "extent_short_m": 0.056,
     "extent_long_m": 0.118, "shape": "slab"},
]


def main():
    # 本机没有 cv2 时，把"画框/编码"替换成桩（本测试只验证解析与映射逻辑）
    V.draw_boxes = lambda img, cands: img
    V._encode_jpeg = lambda img, max_side=V._MAX_IMAGE: "AAAA"

    # 1) 关闭时软失败
    V.config = lambda: {"provider": "none", "endpoint": "", "model": "m", "api_key": "",
                        "timeout": 1.0}
    r = V.classify(fake_image(), CANDS)
    assert r["ok"] is False and "disabled" in r["reason"], r
    cands = [dict(c) for c in CANDS]
    V.label_candidates(fake_image(), cands)
    assert cands[0]["class_source"] == "geometry" and cands[0]["class_label"] is None
    print("provider=none → 软失败、回退 geometry  ✓")

    # 2) OpenAI 形状（```json 包裹）
    V.config = lambda: {"provider": "openai", "endpoint": "http://x/v1/chat/completions",
                        "model": "vl", "api_key": "k", "timeout": 2.0}

    def fake_post_openai(url, payload, key=None, timeout=8.0):
        assert payload["messages"][0]["content"][1]["image_url"]["url"].startswith(
            "data:image/jpeg;base64,")
        text = ('判断如下：\n```json\n'
                '{"objects":[{"index":0,"label":"Cola Bottle","confidence":0.93},'
                '{"index":1,"label":"foam_block","confidence":0.88}]}\n```')
        return {"choices": [{"message": {"content": text}}]}

    V._post_json = fake_post_openai
    cands = [dict(c) for c in CANDS]
    r = V.label_candidates(fake_image(), cands)
    assert r["ok"] and r["labeled"] == 2, r
    assert cands[0]["class_label"] == "cola_bottle", cands[0]
    assert cands[1]["class_label"] == "foam_block", cands[1]
    assert cands[0]["class_source"] == "vision_api"
    print("OpenAI 响应（含 ```json 包裹）→ cola_bottle / foam_block  ✓")

    # 3) 非法 index / 空 label 被丢弃
    def fake_post_bad(url, payload, key=None, timeout=8.0):
        text = '{"objects":[{"index":9,"label":"ghost"},{"index":0,"label":""},' \
               '{"index":1,"label":"Sponge"}]}'
        return {"choices": [{"message": {"content": text}}]}

    V._post_json = fake_post_bad
    cands = [dict(c) for c in CANDS]
    r = V.label_candidates(fake_image(), cands)
    assert r["labeled"] == 1, r
    assert cands[1]["class_label"] == "sponge" and "class_label" not in cands[0] or \
           cands[0].get("class_label") is None, cands
    print("非法 index / 空 label → 丢弃  ✓")

    # 4) 网络异常 → 软失败
    import urllib.error

    def boom(url, payload, key=None, timeout=8.0):
        raise urllib.error.URLError("connection refused")

    V._post_json = boom
    r = V.classify(fake_image(), CANDS)
    assert r["ok"] is False and "network" in r["reason"], r
    print("网络异常 → 软失败（不抛）  ✓")

    # 5) 按语义标签 / 口语名挑
    labeled = [
        {"center_world": [-0.10, -0.50, 0.65], "shape": "tall_cylinder",
         "class_label": "cola_bottle", "footprint_m2": 0.004, "height_m": 0.20},
        {"center_world": [-0.20, -0.47, 0.50], "shape": "slab",
         "class_label": "foam_block", "footprint_m2": 0.007, "height_m": 0.04},
    ]
    p = T.pick_candidate(labeled, "largest", label_hint="foam")
    assert p["chosen"]["class_label"] == "foam_block", p
    p = T.pick_candidate(labeled, "largest", label_hint="可乐")
    assert p["chosen"]["class_label"] == "cola_bottle", p
    p = T.pick_candidate(labeled, "largest", shape_hint="cylinder")
    assert p["chosen"]["shape"] == "tall_cylinder", p
    p = T.pick_candidate(labeled, "largest", label_hint="banana")
    assert p["ok"] is False and "没有标签匹配" in p["reason"], p
    print("按标签/口语名/形状筛 → 正确  ✓")
    print("VISION API TEST PASS")


if __name__ == "__main__":
    main()
