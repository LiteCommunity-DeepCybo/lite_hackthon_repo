#!/usr/bin/python3
"""收手顺序的静态回归测试（不碰 ROS / 不动臂）。

规则（用户定，SKILL §0.4）：**任何收手**都必须
    “先竖直抬高 → 同高水平移开 → 才 goto/home”，
禁止一边横移一边下降/收手。

历史现象：`retreat` 抬到 0.62 后直接 `goto demo`（关节空间插值 = 横移 + 下降），
指尖把已放置的目标扫倒（INC-21）。这个测试把顺序钉在源码里。

跑法：
    /usr/bin/python3 -m pytest scripts/test_retract_order.py -q
"""
import ast
import os
import sys

WS = os.environ.get("LITE_WS", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PKG = os.environ.get("LITE_GRASP_PKG", os.path.join(WS, ".dsh", "skills", "lite-grasp"))
PIPE = os.path.join(PKG, "lite_grasp_agent", "pipeline.py")
DOC = os.path.join(PKG, "SKILL.md")


def _funcs(path):
    with open(path, encoding="utf-8") as f:
        tree = ast.parse(f.read())
    out = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef):
            calls = []
            for sub in ast.walk(node):
                if isinstance(sub, ast.Call):
                    fn = sub.func
                    name = fn.id if isinstance(fn, ast.Name) else getattr(fn, "attr", None)
                    if name:
                        calls.append((sub.lineno, name))
            out[node.name] = sorted(calls)
    return out


def _names_before(calls, marker, target):
    """target 必须在 marker 之后（行号更大）出现；返回是否满足。"""
    m = [ln for ln, n in calls if n == marker]
    t = [ln for ln, n in calls if n == target]
    return bool(m) and bool(t) and min(t) > min(m)


def test_retreat_lifts_clears_then_home():
    calls = _funcs(PIPE)["retreat_safe"]
    names = [n for _, n in calls]
    assert "_clear_back" in names, "retreat_safe 必须调用 _clear_back（水平移开）"
    assert _names_before(calls, "_clear_back", "home"), \
        "retreat_safe 必须先 _clear_back 再 home（禁止从目标上方直接 goto demo）"


def test_place_block_lifts_clears_after_release():
    calls = _funcs(PIPE)["place_on_block"]
    names = [n for _, n in calls]
    assert "_clear_back" in names, "place_on_block 松爪后必须 _clear_back"
    assert _names_before(calls, "open_gripper", "_clear_back"), \
        "place_on_block 必须松爪之后才移开"


def test_place_block_returns_to_demo():
    """收手三步之三：place_on_block 在“抬+移开”之后必须回 demo。"""
    calls = _funcs(PIPE)["place_on_block"]
    assert _names_before(calls, "_clear_back", "home"), \
        "place_on_block 必须 _clear_back 之后再 home(demo)"


def test_clear_back_is_horizontal_only():
    """静态确认 _clear_back 的候选点 z 都取 p0[2]（纯水平），不做斜线下降。"""
    with open(PIPE, encoding="utf-8") as f:
        src = f.read()
    seg = src[src.index("def _clear_back"):src.index("def retreat_safe")]
    assert "float(p0[2])" in seg
    # 候选目标里出现 z 偏移就意味着斜着走
    assert "+ 0.0" not in seg
    assert "p0[2] + " not in seg and "p0[2] - " not in seg


def test_doc_has_three_step_rule():
    with open(DOC, encoding="utf-8") as f:
        doc = f.read()
    assert "同高水平移开" in doc
    assert "禁止末端一边横移一边下降" in doc
    assert "收手即退" in doc
