#!/usr/bin/env python3
"""生成合成测试图：**真值已知**，用于量化"点/框/描述"的精度边界。

为什么用合成图而不是真实场景：真实场景没有像素级真值，只能目测；合成图可以有精确
bbox 与属性真值，于是"误差多少像素、IoU 多少、多小的对象开始点不准"都能算出来。

产出（默认 bench/data/synthetic/）：
    case_XX.png        图
    manifest.json      每个用例的真值：目标名、bbox、尺寸、颜色、左右、问答对
"""

from __future__ import annotations

import json
import pathlib
import random

from PIL import Image, ImageDraw

OUT = pathlib.Path(__file__).parent / "data" / "physbrain_synthetic"
W, H = 640, 480
BG = (206, 178, 140)          # 木色桌面
COLORS = {"red": (200, 40, 40), "green": (40, 150, 70), "blue": (40, 90, 200)}


def _canvas() -> tuple[Image.Image, ImageDraw.ImageDraw]:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    # 固定几条参考线，模拟桌面纹理，避免"纯色背景"这种不真实的极简场景
    for y in range(60, H, 90):
        d.line([(0, y), (W, y)], fill=(190, 162, 126), width=2)
    return img, d


def _draw_shape(d, kind: str, box: tuple[int, int, int, int], color: tuple[int, int, int]) -> None:
    if kind == "square":
        d.rectangle(box, fill=color, outline=(40, 40, 40), width=2)
    else:
        d.ellipse(box, fill=color, outline=(40, 40, 40), width=2)


def _distractors(d, rng: random.Random, avoid: tuple[int, int, int, int]) -> None:
    """撒几个干扰物，避免"画面里只有一个东西"这种过易场景。"""
    for _ in range(3):
        kind = rng.choice(["square", "circle"])
        size = rng.choice([30, 45, 60])
        x = rng.randint(20, W - size - 20)
        y = rng.randint(20, H - size - 20)
        box = (x, y, x + size, y + size)
        if not (box[2] < avoid[0] or box[0] > avoid[2] or box[3] < avoid[1] or box[1] > avoid[3]):
            continue
        color = rng.choice([COLORS["green"], COLORS["blue"]])
        _draw_shape(d, kind, box, color)


def build(seed: int = 7) -> dict:
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("case_*.png"):
        old.unlink()
    rng = random.Random(seed)
    cases: list[dict] = []

    # ---- A. 尺度系列：单个红方块，尺寸从 24 到 140，测"多小开始点不准" --------------
    sizes = [24, 32, 40, 56, 72, 96, 120, 140]
    positions = [(120, 120), (400, 150), (240, 300), (420, 320)]
    idx = 0
    for size in sizes:
        for pos in positions[:2]:
            img, d = _canvas()
            x, y = pos
            box = (x, y, x + size, y + size)
            _distractors(d, rng, box)
            _draw_shape(d, "square", box, COLORS["red"])
            name = f"case_{idx:02d}.png"
            img.save(OUT / name)
            cases.append({
                "family": "point_scale",
                "image": name,
                "target": "the red square",
                "gt_box": list(box),
                "size_px": size,
                "gt_center": [(box[0] + box[2]) / 2, (box[1] + box[3]) / 2],
            })
            idx += 1

    # ---- B. 描述系列：受控场景 + 关键词可判定的问答 -------------------------------
    # 场景 1：三个红方块（左二右一）+ 一个蓝圆
    img, d = _canvas()
    reds = [(90, 150, 150, 210), (170, 260, 230, 320), (430, 180, 490, 240)]
    for b in reds:
        _draw_shape(d, "square", b, COLORS["red"])
    blue_circle = (500, 330, 570, 400)
    _draw_shape(d, "circle", blue_circle, COLORS["blue"])
    name = "case_desc_1.png"
    img.save(OUT / name)
    cases.append({
        "family": "describe",
        "image": name,
        "scene": "三个红方块（两个在左半、一个在右半）+ 一个蓝圆",
        "qa": [
            {"q": "How many red squares are in the image?", "kind": "count",
             "expect": 3, "kw": ["3", "three"]},
            {"q": "What colour is the square in the upper left?", "kind": "colour",
             "expect": "red", "kw": ["red"]},
            {"q": "Is the blue circle on the left or on the right?", "kind": "side",
             "expect": "right", "kw": ["right"]},
            {"q": "Is there a green triangle in the image?", "kind": "absence",
             "expect": "no", "kw": ["no", "not", "none", "isn't", "is not"]},
        ],
    })

    # 场景 2：一个大绿方块 + 两个红干扰
    img, d = _canvas()
    green = (300, 200, 440, 340)
    _draw_shape(d, "square", green, COLORS["green"])
    _draw_shape(d, "square", (60, 80, 130, 150), COLORS["red"])
    _draw_shape(d, "circle", (480, 60, 550, 130), COLORS["blue"])
    name = "case_desc_2.png"
    img.save(OUT / name)
    cases.append({
        "family": "describe",
        "image": name,
        "scene": "一个大绿方块 + 一个红方块 + 一个蓝圆",
        "qa": [
            {"q": "What colour is the largest square?", "kind": "colour",
             "expect": "green", "kw": ["green"]},
            {"q": "How many blue circles are there?", "kind": "count",
             "expect": 1, "kw": ["1", "one"]},
            {"q": "Is the red square on the left or on the right?", "kind": "side",
             "expect": "left", "kw": ["left"]},
            {"q": "Is there a yellow star in the image?", "kind": "absence",
             "expect": "no", "kw": ["no", "not", "none", "isn't", "is not"]},
        ],
    })

    # ---- C. 规划系列：指令 + 场景里的对象（用于 lint 是否提到、是否自相矛盾）-------
    img, d = _canvas()
    _draw_shape(d, "square", (250, 300, 380, 430), COLORS["red"])      # 红方块
    _draw_shape(d, "circle", (420, 120, 500, 200), COLORS["blue"])     # 蓝圆
    name = "case_plan_1.png"
    img.save(OUT / name)
    cases.append({
        "family": "plan",
        "image": name,
        "scene": "红方块与蓝圆",
        "objects": ["red square", "blue circle"],
        "instructions": [
            "pick up the red square and place it on top of the blue circle",
            "move the blue circle to the left side of the table",
            "stack the blue circle on the red square",
        ],
    })

    manifest = {"width": W, "height": H, "seed": seed, "cases": cases}
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
    counts: dict[str, int] = {}
    for c in cases:
        counts[c["family"]] = counts.get(c["family"], 0) + 1
    return {"dir": str(OUT), "by_family": counts}


if __name__ == "__main__":
    print(json.dumps(build(), ensure_ascii=False, indent=2))
